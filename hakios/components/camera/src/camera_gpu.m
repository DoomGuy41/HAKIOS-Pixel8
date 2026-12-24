/*
 * The cameras' moving picture made by the GPU (2026-12-23): the frame's 2x2 cells coloured into a texture of a cell a
 * pixel, then drawn from it into the output's Y and CbCr planes with the texture units' own bilinear scaling. The same
 * picture as camera_isp.c's render_nv12_vector(), which stays for when this cannot (no Metal, a shader that does not
 * build, a surface that cannot be written, a frame not at the start of its pages): false then.
 *
 * MRC: the library is built without ARC.
 */
#import <Foundation/Foundation.h>
#import <IOSurface/IOSurfaceRef.h>
#import <Metal/Metal.h>
#include "camera_gpu.h"

static const char *const source =
    "#include <metal_stdlib>\n"
    "using namespace metal;\n"
    "struct Params { float4 row[3]; float4 lines[4]; uint4 place; uint stride, header, cells_w, cells_h; float4 crop; uint2 size; uint video, turned, shading, pad; float4 bend; };\n"
    /* one cell's four sites, less black */
    "static uint4 cell(device const uchar *p, uint o, uint stride) {\n"
    "  device const uchar *q = p + stride; uint a = p[4] >> (o * 2), b = q[4] >> (o * 2);\n"
    "  return uint4(p[o] << 2 | (a & 3), p[o + 1] << 2 | (a >> 2 & 3), q[o] << 2 | (b & 3), q[o + 1] << 2 | (b >> 2 & 3)); }\n"
    "static float4 colour(uint4 v, constant Params &u, constant uchar *curve, float3 shade) {\n"
    "  v = max(v, 64u) - 64u;\n"
    "  float3 c = float3(v[u.place[0]], float(v[u.place[1]] + v[u.place[2]]) * 0.5, v[u.place[3]]) * shade;\n"
    "  float3 l = clamp(float3(dot(u.row[0].xyz, c), dot(u.row[1].xyz, c), dot(u.row[2].xyz, c)) + 0.5, 0.0, 4095.0); uint3 i = uint3(l);\n"
    "  return float4(float3(curve[i.x], curve[i.y], curve[i.z]) / 255.0, 1); }\n"
    "static float3 shading(constant packed_float3 *g, float2 at) {\n"
    "  float2 p = at * float2(16, 12); uint2 i = min(uint2(p), uint2(15, 11)); float2 f = p - float2(i); uint n = i.y * 17 + i.x;\n"
    "  return mix(mix(float3(g[n]), float3(g[n + 1]), f.x), mix(float3(g[n + 17]), float3(g[n + 18]), f.x), f.y); }\n"
    /* a group of five bytes: two cells */
    "kernel void cells(device const uchar *raw [[buffer(0)]], constant Params &u [[buffer(1)]], constant uchar *curve [[buffer(2)]],\n"
    "    constant packed_float3 *grid [[buffer(3)]], texture2d<float, access::write> out [[texture(0)]], uint2 id [[thread_position_in_grid]]) {\n"
    "  device const uchar *p = raw + u.header + ulong(id.y) * 2 * u.stride + id.x * 5; float3 s = 1;\n"
    "  if (u.shading) s = shading(grid, float2(id.x * 2, id.y) / float2(u.cells_w - 1, u.cells_h - 1));\n"
    "  out.write(colour(cell(p, 0, u.stride), u, curve, s), uint2(id.x * 2, id.y));\n"
    "  out.write(colour(cell(p, 2, u.stride), u, curve, s), uint2(id.x * 2 + 1, id.y)); }\n"
    /* two by two pixels of the picture */
    "kernel void planes(texture2d<float> in [[texture(0)]], texture2d<float, access::write> luma [[texture(1)]],\n"
    "    texture2d<float, access::write> chroma [[texture(2)]], constant Params &u [[buffer(1)]], uint2 id [[thread_position_in_grid]]) {\n"
    "  constexpr sampler s(coord::normalized, address::clamp_to_edge, filter::linear);\n"
    "  float3 sum = 0; float scale = u.video ? 219.0 / 255.0 : 1.0, base = u.video ? 16.0 / 255.0 : 0.0;\n"
    "  for (uint n = 0; n < 4; n++) {\n"
    "    uint2 at = min(id * 2 + uint2(n & 1, n >> 1), u.size - 1); float2 t = (float2(at) + 0.5) / float2(u.size);\n"
    "    if (u.turned) t = 1 - t;\n"
    "    float2 at_sensor = u.crop.xy + t * u.crop.zw;\n"
    /* the lens's barrel (isp->bend): r in half diagonals of the sensor */
    "    if (u.bend.x > 0) { float2 cells = float2(u.cells_w, u.cells_h), p = (at_sensor - 0.5) * cells; float r = dot(p, p) * 4 / dot(cells, cells);\n"
    "      at_sensor = 0.5 + p * (u.bend.x * (1 + r * (u.bend.y + r * (u.bend.z + r * u.bend.w)))) / cells; }\n"
    "    float3 c = in.sample(s, at_sensor, level(0)).rgb; sum += c;\n"
    "    luma.write(float4(dot(c, float3(0.299, 0.587, 0.114)) * scale + base), at); }\n"
    "  sum *= 0.25; float y = dot(sum, float3(0.299, 0.587, 0.114)), k = u.video ? 224.0 / 255.0 : 1.0;\n"
    "  chroma.write(float4((sum.b - y) / 1.772 * k + 128.0 / 255.0, (sum.r - y) / 1.402 * k + 128.0 / 255.0, 0, 1), id); }\n";

struct params {
	float           row[3][4], lines[4][4];
	uint32_t        place[4], stride, header, cells_w, cells_h;
	float           crop[4];
	uint32_t        size[2], video, turned, shading, pad;
	uint32_t        fill[2];        /* (to 16 bytes, as Metal lays out what follows) */
	float           bend[4];
};

static id<MTLDevice> device;
static id<MTLCommandQueue> queue;
static id<MTLComputePipelineState> make_cells, make_planes;
static id<MTLBuffer> curve;
static id<MTLTexture> between;
static struct { id<MTLBuffer> buffer; const void *at; } frames[6];     /* the raw frames' memory, by address */
static char why[160];

const char *
camera_gpu_problem(void)
{
	return why;
}

static bool
failed(NSString *what)
{
	strlcpy(why, what.UTF8String ?: "?", sizeof(why));
	return false;
}

static bool
set_up(void)
{
	static int state;       /* 0 not tried, 1 there, 2 not */
	NSError *error = nil;

	if (state != 0) {
		return state == 1;
	}
	state = 2;
	device = MTLCreateSystemDefaultDevice();
	if (device == nil) {
		return failed(@"no Metal device");
	}
	id<MTLLibrary> library = [device newLibraryWithSource:@(source) options:nil error:&error];
	if (library == nil) {
		return failed([NSString stringWithFormat:@"the shaders: %@", error.localizedDescription]);
	}
	id<MTLFunction> f = [library newFunctionWithName:@"cells"], g = [library newFunctionWithName:@"planes"];
	make_cells = f == nil ? nil : [device newComputePipelineStateWithFunction:f error:&error];
	make_planes = g == nil ? nil : [device newComputePipelineStateWithFunction:g error:&error];
	[f release], [g release], [library release];
	queue = [device newCommandQueue];
	curve = [device newBufferWithLength:4096 options:MTLResourceStorageModeShared];
	if (make_cells == nil || make_planes == nil || queue == nil || curve == nil) {
		return failed([NSString stringWithFormat:@"the pipelines: %@", error.localizedDescription]);
	}
	state = 1;
	return true;
}

void
camera_gpu_forget(const void *buffer)
{
	for (unsigned i = 0; i < sizeof(frames) / sizeof(frames[0]); i++) {
		if (frames[i].at == buffer && buffer != NULL) {
			[frames[i].buffer release];
			frames[i].buffer = nil;
			frames[i].at = NULL;
		}
	}
}

static id<MTLTexture>
plane(IOSurfaceRef surface, NSUInteger n, MTLPixelFormat format, uint32_t width, uint32_t height)
{
	MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format width:width height:height mipmapped:NO];

	d.usage = MTLTextureUsageShaderWrite;
	return [[device newTextureWithDescriptor:d iosurface:surface plane:n] autorelease];
}

bool
camera_gpu_nv12(const struct isp *isp, const struct hakios_camera_frame *f, const void *buffer, size_t bytes, IOSurfaceRef surface,
    uint32_t width, uint32_t height, bool video_range)
{
	struct params u = { 0 };
	uint32_t cells_w = f->width / 2, cells_h = f->height / 2;
	bool good = false;

	if (surface == NULL || ((uintptr_t)buffer & 0x3fff) != 0 || f->black != 64 || (cells_w & 1) != 0) {
		return failed(@"a frame or a surface not for it");
	}
	@autoreleasepool {
		if (!set_up()) {
			return false;
		}
		id<MTLBuffer> frame = nil;
		static unsigned last;

		for (unsigned i = 0; i < sizeof(frames) / sizeof(frames[0]); i++) {
			frame = frames[i].at == buffer ? frames[i].buffer : frame;
		}
		if (frame == nil) {
			frame = [device newBufferWithBytesNoCopy:(void *)buffer length:(bytes + 0x3fff) & ~(size_t)0x3fff
			    options:MTLResourceStorageModeShared deallocator:nil];
			if (frame != nil) {
				last = (last + 1) % (sizeof(frames) / sizeof(frames[0]));
				[frames[last].buffer release];
				frames[last].buffer = frame;
				frames[last].at = buffer;
			}
		}
		if (between == nil || between.width != cells_w || between.height != cells_h) {
			MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
			    width:cells_w height:cells_h mipmapped:NO];

			d.usage = MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite;
			d.storageMode = MTLStorageModePrivate;
			[between release];
			between = [device newTextureWithDescriptor:d];
		}
		id<MTLTexture> luma = plane(surface, 0, MTLPixelFormatR8Unorm, width, height);
		id<MTLTexture> chroma = plane(surface, 1, MTLPixelFormatRG8Unorm, (width + 1) / 2, (height + 1) / 2);

		if (frame == nil || between == nil || luma == nil || chroma == nil) {
			return failed(@"no buffer or texture");
		}
		isp_gpu_values(isp, f, width, height, u.row, u.place, u.crop);
		u.stride = f->stride;
		u.header = f->header_bytes;
		u.cells_w = cells_w;
		u.cells_h = cells_h;
		u.size[0] = width;
		u.size[1] = height;
		u.video = video_range;
		u.turned = isp->turned;
		u.shading = isp->lsc.on;
		memcpy(u.bend, isp->bend, sizeof(u.bend));
		memcpy(curve.contents, isp->gamma, sizeof(isp->gamma));

		id<MTLCommandBuffer> work = [queue commandBuffer];
		id<MTLComputeCommandEncoder> pass = [work computeCommandEncoder];
		float grid[LSC_H][LSC_W][3];

		for (int y = 0; y < LSC_H; y++) {
			for (int x = 0; x < LSC_W; x++) {
				for (int c = 0; c < 3; c++) {
					grid[y][x][c] = isp->lsc.on ? isp->lsc.gain[c][y][x] : 1;
				}
			}
		}
		[pass setComputePipelineState:make_cells];
		[pass setBuffer:frame offset:0 atIndex:0];
		[pass setBytes:&u length:sizeof(u) atIndex:1];
		[pass setBuffer:curve offset:0 atIndex:2];
		[pass setBytes:grid length:sizeof(grid) atIndex:3];
		[pass setTexture:between atIndex:0];
		[pass dispatchThreads:MTLSizeMake(cells_w / 2, cells_h, 1) threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
		[pass setComputePipelineState:make_planes];
		[pass setTexture:luma atIndex:1];
		[pass setTexture:chroma atIndex:2];
		[pass dispatchThreads:MTLSizeMake((width + 1) / 2, (height + 1) / 2, 1) threadsPerThreadgroup:MTLSizeMake(8, 8, 1)];
		[pass endEncoding];
		[work commit];
		[work waitUntilCompleted];
		good = work.status == MTLCommandBufferStatusCompleted;
		if (!good) {
			failed([NSString stringWithFormat:@"the GPU: %@", work.error.localizedDescription]);
		}
	}
	return good;
}
