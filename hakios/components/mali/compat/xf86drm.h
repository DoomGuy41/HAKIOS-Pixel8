/* xf86drm.h for the iOS build of Mesa (from WinOnP8 win/umd/compat): libdrm's types (layout as libdrm 2.4). The calls
 * Mesa's panthor backend makes on /dev/mali0 (drmGetVersion, GEM close, sync objects) are real, in ../kbshim.c;
 * device enumeration, PRIME and sync files are failing stubs (Darwin has no dma-buf or sync_file). */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <errno.h>
#include <drm-uapi/drm.h>

#define DRM_NODE_PRIMARY 0
#define DRM_NODE_CONTROL 1
#define DRM_NODE_RENDER 2
#define DRM_NODE_MAX 3
#define DRM_BUS_PCI 0
#define DRM_BUS_USB 1
#define DRM_BUS_PLATFORM 2
#define DRM_BUS_HOST1X 3
#define DRM_BUS_FAUX 4
#define DRM_DEVICE_GET_PCI_REVISION (1 << 0)
#define DRM_PLATFORM_DEVICE_NAME_LEN 512
#define DRM_HOST1X_DEVICE_NAME_LEN 512
#define DRM_FAUX_DEVICE_NAME_LEN 512
#define DRM_DIR_NAME "/dev/dri"
#define DRM_RENDER_MINOR_NAME "renderD"

typedef struct _drmVersion {
	int version_major, version_minor, version_patchlevel;
	int name_len; char *name;
	int date_len; char *date;
	int desc_len; char *desc;
} drmVersion, *drmVersionPtr;
typedef struct _drmPciBusInfo { uint16_t domain; uint8_t bus, dev, func; } drmPciBusInfo, *drmPciBusInfoPtr;
typedef struct _drmPciDeviceInfo { uint16_t vendor_id, device_id, subvendor_id, subdevice_id; uint8_t revision_id; } drmPciDeviceInfo, *drmPciDeviceInfoPtr;
typedef struct _drmUsbBusInfo { uint8_t bus, dev; } drmUsbBusInfo, *drmUsbBusInfoPtr;
typedef struct _drmUsbDeviceInfo { uint16_t vendor, product; } drmUsbDeviceInfo, *drmUsbDeviceInfoPtr;
typedef struct _drmPlatformBusInfo { char fullname[DRM_PLATFORM_DEVICE_NAME_LEN]; } drmPlatformBusInfo, *drmPlatformBusInfoPtr;
typedef struct _drmPlatformDeviceInfo { char **compatible; } drmPlatformDeviceInfo, *drmPlatformDeviceInfoPtr;
typedef struct _drmHost1xBusInfo { char fullname[DRM_HOST1X_DEVICE_NAME_LEN]; } drmHost1xBusInfo, *drmHost1xBusInfoPtr;
typedef struct _drmHost1xDeviceInfo { char **compatible; } drmHost1xDeviceInfo, *drmHost1xDeviceInfoPtr;
typedef struct _drmFauxBusInfo { char name[DRM_FAUX_DEVICE_NAME_LEN]; } drmFauxBusInfo, *drmFauxBusInfoPtr;
typedef struct _drmDevice {
	char **nodes;
	int available_nodes;
	int bustype;
	union { drmPciBusInfoPtr pci; drmUsbBusInfoPtr usb; drmPlatformBusInfoPtr platform; drmHost1xBusInfoPtr host1x; drmFauxBusInfoPtr faux; } businfo;
	union { drmPciDeviceInfoPtr pci; drmUsbDeviceInfoPtr usb; drmPlatformDeviceInfoPtr platform; drmHost1xDeviceInfoPtr host1x; } deviceinfo;
} drmDevice, *drmDevicePtr;

#define P8_DRM_FAIL { errno = ENODEV; return -ENODEV; }
#define P8_DRM_NOTSUP { errno = ENOTSUP; return -ENOTSUP; }
#include <sys/ioctl.h>
/* libdrm's retry loop over ioctl(): pan_kmod_ioctl() uses it on the kbase fd too (p8kbase.c) */
static inline int drmIoctl(int fd, unsigned long req, void *arg)
{
	int r;
	do r = ioctl(fd, req, arg); while (r == -1 && (errno == EINTR || errno == EAGAIN));
	return r;
}
static inline int drmGetDevice2(int fd, uint32_t flags, drmDevicePtr *d) { (void)fd; (void)flags; *d = NULL; P8_DRM_FAIL }
static inline int drmGetDevice(int fd, drmDevicePtr *d) { (void)fd; *d = NULL; P8_DRM_FAIL }
static inline void drmFreeDevice(drmDevicePtr *d) { (void)d; }
static inline int drmGetDevices2(uint32_t flags, drmDevicePtr devs[], int max) { (void)flags; (void)devs; (void)max; return 0; }
static inline int drmGetDevices(drmDevicePtr devs[], int max) { (void)devs; (void)max; return 0; }
static inline void drmFreeDevices(drmDevicePtr devs[], int n) { (void)devs; (void)n; }
static inline int drmDevicesEqual(drmDevicePtr a, drmDevicePtr b) { (void)a; (void)b; return 0; }
static inline int drmGetDeviceFromDevId(uint64_t id, uint32_t flags, drmDevicePtr *d) { (void)id; (void)flags; *d = NULL; P8_DRM_FAIL }
static inline char *drmGetRenderDeviceNameFromFd(int fd) { (void)fd; return NULL; }
static inline char *drmGetDeviceNameFromFd2(int fd) { (void)fd; return NULL; }
static inline int drmGetNodeTypeFromFd(int fd) { (void)fd; P8_DRM_FAIL }
static inline int drmOpenWithType(const char *n, const char *b, int t) { (void)n; (void)b; (void)t; P8_DRM_FAIL }
static inline int drmSetClientCap(int fd, uint64_t c, uint64_t v) { (void)fd; (void)c; (void)v; P8_DRM_FAIL }
static inline int drmGetCap(int fd, uint64_t c, uint64_t *v) { (void)fd; (void)c; (void)v; P8_DRM_FAIL }
static inline int drmPrimeHandleToFD(int fd, uint32_t h, uint32_t f, int *pfd) { (void)fd; (void)h; (void)f; (void)pfd; P8_DRM_NOTSUP }
static inline int drmPrimeFDToHandle(int fd, int pfd, uint32_t *h) { (void)fd; (void)pfd; (void)h; P8_DRM_NOTSUP }
static inline int drmSyncobjHandleToFD(int fd, uint32_t h, int *o) { (void)fd; (void)h; (void)o; P8_DRM_NOTSUP }
static inline int drmSyncobjFDToHandle(int fd, int o, uint32_t *h) { (void)fd; (void)o; (void)h; P8_DRM_NOTSUP }
static inline int drmSyncobjImportSyncFile(int fd, uint32_t h, int s) { (void)fd; (void)h; (void)s; P8_DRM_NOTSUP }
static inline int drmSyncobjExportSyncFile(int fd, uint32_t h, int *s) { (void)fd; (void)h; (void)s; P8_DRM_NOTSUP }

/* ../kbshim.c */
drmVersionPtr drmGetVersion(int fd);
void drmFreeVersion(drmVersionPtr v);
int drmCloseBufferHandle(int fd, uint32_t handle);
int drmSyncobjCreate(int fd, uint32_t flags, uint32_t *handle);
int drmSyncobjDestroy(int fd, uint32_t handle);
int drmSyncobjWait(int fd, uint32_t *handles, unsigned n, int64_t timeout, unsigned flags, uint32_t *first);
int drmSyncobjTimelineWait(int fd, uint32_t *handles, uint64_t *points, unsigned n, int64_t timeout, unsigned flags,
    uint32_t *first);
int drmSyncobjReset(int fd, const uint32_t *handles, uint32_t n);
int drmSyncobjSignal(int fd, const uint32_t *handles, uint32_t n);
int drmSyncobjTimelineSignal(int fd, const uint32_t *handles, uint64_t *points, uint32_t n);
int drmSyncobjQuery(int fd, uint32_t *handles, uint64_t *points, uint32_t n);
int drmSyncobjQuery2(int fd, uint32_t *handles, uint64_t *points, uint32_t n, uint32_t flags);
int drmSyncobjTransfer(int fd, uint32_t dst, uint64_t dst_point, uint32_t src, uint64_t src_point, uint32_t flags);
