#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <pthread.h>
#include <errno.h>
#include <string.h>
#include <iostream>

#include "common/align.h"
#include "shmmem.h"

namespace ehawkeye {
namespace modules  {
namespace units    {

shmmem::shmmem(const std::string name, int size, bool create) : name(name), elmSize(size), fd(-1), base(nullptr), header(nullptr), dataRegion(nullptr) {
    this->totalSize = this->elmSize * shm_frame_size;
    if (!this->initSharedRegion(create)) {
        std::cerr << "initSyncPrimitives failed\n";
    }
}

shmmem::~shmmem() {
    if (this->header) { this->cond.notify_all(&this->header->consumer); }
    if (this->base)   { munmap(this->base, this->totalSize); this->base = nullptr; }
    if (this->fd > 0) { close(this->fd); }
}

bool shmmem::initSharedRegion(bool create) {
    int flags = O_RDWR; if (create) { flags |= O_CREAT; }
    this->fd = ::shm_open(this->name.c_str(), flags, 0644);
    if (this->fd < 0) {
        std::cerr << "shm_open " << this->name << " failed: " << strerror(errno);
        return false;
    }

    if (create) {
        if (auto result = ::ftruncate(this->fd, (off_t)this->totalSize); result != 0) {
            std::cerr << "ftruncate failed: " << strerror(errno);
            return false;
        }
    }

    this->base = ::mmap(nullptr, this->totalSize, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_LOCKED, this->fd, 0);
    if (this->base == MAP_FAILED) {
        std::cerr << "mmap failed: " << strerror(errno);
        this->base = nullptr;
        return false;
    }

    this->header           = (SharedHeader*)this->base;
    this->dataRegion       = (char*)this->base + ehawkeye::modules::common::align(sizeof(SharedHeader), 4096);
    this->header->magic    = shm_mem_magic;
    this->header->count    = this->elmSize;
    this->header->version  = 1;
    this->header->index.store(0, std::memory_order_relaxed);
    this->header->consumer.store(0, std::memory_order_relaxed);
    if (create) {
        this->header->index.store(0, std::memory_order_relaxed);
        for (size_t i = 0; i < this->header->count; i++) {
            shmdata* shm = (shmdata*)(this->dataRegion + i * shm_frame_size);
            shm->len     = 0;
        }
    }    
    return true;
}

int shmmem::write(void* data, int size) {
    auto writeBytes = [this](const void* src, int32_t n) -> int32_t {
        shmdata* shm = (shmdata*)(this->dataRegion + this->offset());
        if (n < (shm_frame_size - sizeof(shmdata))) {
            shm->len = n;
        } else {
            shm->len = shm_frame_size - sizeof(shmdata);
        }
        memcpy(shm->data, src, shm->len);
        return shm->len;
    };

    this->header->index++;
    int result = writeBytes(data, size);
    std::cout << "index = " << this->header->index.load(std::memory_order_relaxed);
    this->cond.notify_all(&this->header->consumer);
    return result;
}

int shmmem::write(void* header, int hsize, void* data, int dsize) {
    auto writeBytes = [this](const void* header, int hsize, const void* src, int32_t n) -> int32_t {
        shmdata* shm = (shmdata*)(this->dataRegion + this->offset());
        if ((n + hsize) < (shm_frame_size - sizeof(shmdata))) {
            shm->len = n + hsize;
        } else {
            shm->len = shm_frame_size - sizeof(shmdata);
        }
        memcpy(shm->data, header, hsize);
        memcpy(shm->data + hsize, src, shm->len - hsize);
        return shm->len;
    };

    this->header->index++;
    int result = writeBytes(header, hsize, data, dsize);
    std::cout << "index = " << this->header->index.load(std::memory_order_relaxed);
    this->cond.notify_all(&this->header->consumer);
    return result;
}

int shmmem::nocopyWriteKeep(void** data, int& size) {
    this->header->index++;
    shmdata* shm = (shmdata*)(this->dataRegion + this->offset());
    *data = shm->data;
    size  = shm_frame_size - sizeof(shmdata);
    return this->header->index.load(std::memory_order_relaxed);
}

int shmmem::nocopyWriteRelease(int index, int size) {
    shmdata* shm = (shmdata*)(this->dataRegion + this->offset());
    shm->len     = size > (shm_frame_size - sizeof(shmdata)) ? (shm_frame_size - sizeof(shmdata)) : size;
    this->cond.notify_all(&this->header->consumer);
    return 0;
}

int shmmem::read(void* data, int size) {
    auto readBytes = [this](void* dst, int n) -> int32_t {
        shmdata* shm = (shmdata*)(this->dataRegion + this->offset());
        int len = 0;
        if (n >= shm->len && shm->len <= (shm_frame_size - sizeof(shmdata))) {
            len = shm->len;
        } else {
            len = shm_frame_size - sizeof(shmdata);
        }
        memcpy(dst, shm->data, len);
        return len;
    };

    this->cond.wait(&this->header->consumer);
    int32_t len = readBytes(data, size);
    return len;
}

int shmmem::nocopyRead(void** data, int& size) {
    this->cond.wait(&this->header->consumer);

    shmdata* shm = (shmdata*)(this->dataRegion + this->offset());
    size         = (size >= (shm_frame_size - sizeof(shmdata))) ? (shm_frame_size - sizeof(shmdata)) : shm->len;
    *data        = shm->data;
    return 0;;
}

int shmmem::nocopyRead(void** data, int& size, int index) {
    shmdata* shm = (shmdata*)(this->dataRegion + this->offsetByIndex(index));
    size         = (size >= (shm_frame_size - sizeof(shmdata))) ? (shm_frame_size - sizeof(shmdata)) : shm->len;
    *data        = shm->data;
    return index;
}

// 唤醒阻塞在 read()/nocopyRead() 上的消费者：用于进程退出时解除等待，
// 否则调用方 join 读线程会永久卡在 futex 上
int shmmem::wakeup() {
    this->cond.notify_all(&this->header->consumer);
    return 0;
}

} // namespace units
} // namespace modules
} // namespace ehawkeye
