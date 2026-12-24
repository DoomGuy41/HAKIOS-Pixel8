/* linux/types.h for the iOS build of Mesa (from WinOnP8 win/umd/compat): the fixed-size types of the kernel uapi headers. */
#pragma once
#include <stdint.h>
typedef uint8_t __u8; typedef int8_t __s8;
typedef uint16_t __u16; typedef int16_t __s16;
typedef uint32_t __u32; typedef int32_t __s32;
typedef uint64_t __u64; typedef int64_t __s64;
typedef __u16 __le16; typedef __u16 __be16;
typedef __u32 __le32; typedef __u32 __be32;
typedef __u64 __le64; typedef __u64 __be64;
