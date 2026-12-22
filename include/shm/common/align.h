#ifndef __EHAWKEYE_MODULES_COMMON_ALIGN_H__
#define __EHAWKEYE_MODULES_COMMON_ALIGN_H__

namespace ehawkeye {
namespace modules  {
namespace common   {

inline int align(int value, int alignment) {
    return (value + alignment - 1) & ~(alignment - 1);
}

} // namespace common
} // namespace modules
} // namespace ehawkeye

#endif//__EHAWKEYE_MODULES_COMMON_ALIGN_H__
