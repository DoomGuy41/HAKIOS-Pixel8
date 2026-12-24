/* sys/sysmacros.h for the iOS build of Mesa (from WinOnP8 win/umd/compat): device number macros (Linux encoding). */
#pragma once
#define major(d) ((unsigned)(((d) >> 8) & 0xfff))
#define minor(d) ((unsigned)(((d) & 0xff) | (((d) >> 12) & 0xfff00)))
#define makedev(ma, mi) ((((ma) & 0xfff) << 8) | ((mi) & 0xff) | (((mi) & 0xfff00) << 12))
