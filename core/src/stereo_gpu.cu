#include "stereo_gpu.hpp"

#include <cuda_runtime.h>

#include <stdexcept>
#include <string>

namespace p6v {
namespace {

void check(cudaError_t e, const char *what) {
    if (e != cudaSuccess) throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(e));
}

template <class T>
struct View {
    T *data;
    size_t pitch;
    __device__ T &at(int x, int y) const {
        return *reinterpret_cast<T *>(reinterpret_cast<char *>(data) + size_t(y) * pitch + size_t(x) * sizeof(T));
    }
};

template <class T>
struct Buffer {
    T *data = nullptr;
    size_t pitch = 0;
    void create(int w, int h) { check(cudaMallocPitch(&data, &pitch, w * sizeof(T), h), "device memory"); }
    ~Buffer() { cudaFree(data); }
    View<T> view() const { return {data, pitch}; }
};

cudaTextureObject_t texture(const cudaResourceDesc &r, cudaTextureReadMode mode, cudaTextureAddressMode border) {
    cudaTextureDesc t = {};
    t.addressMode[0] = t.addressMode[1] = border;
    t.filterMode = cudaFilterModeLinear;
    t.readMode = mode;
    cudaTextureObject_t o = 0;
    check(cudaCreateTextureObject(&o, &r, &t, nullptr), "texture");
    return o;
}

__global__ void rectify_half(cudaTextureObject_t src, RectifyMap m, View<float> out, View<uint8_t> out8, int w, int h) {
    const int u = blockIdx.x * blockDim.x + threadIdx.x, v = blockIdx.y * blockDim.y + threadIdx.y;
    if (u >= w || v >= h) return;
    float sum = 0;
    for (int k = 0; k < 4; ++k) {                // mean of the four full-size pixels
        const float a = (2 * u + (k & 1) - m.rcx) / m.f, b = (2 * v + (k >> 1) - m.rcy) / m.f;
        const float X = m.Rt[0] * a + m.Rt[1] * b + m.Rt[2], Y = m.Rt[3] * a + m.Rt[4] * b + m.Rt[5],
                    Z = m.Rt[6] * a + m.Rt[7] * b + m.Rt[8];
        const float x = X / Z, y = Y / Z, r2 = x * x + y * y;
        const float radial = 1 + r2 * (m.dist[0] + r2 * (m.dist[1] + r2 * m.dist[4]));
        const float xd = x * radial + 2 * m.dist[2] * x * y + m.dist[3] * (r2 + 2 * x * x);
        const float yd = y * radial + m.dist[2] * (r2 + 2 * y * y) + 2 * m.dist[3] * x * y;
        sum += tex2D<float>(src, m.fx * xd + m.cx + 0.5f, m.fy * yd + m.cy + 0.5f);
    }
    const float g = sum * (255.f / 4);
    out.at(u, v) = g;
    out8.at(u, v) = uint8_t(g + 0.5f);
}

// The right picture with its horizontal slope (3 x 3 Sobel), to be sampled together.
__global__ void add_slope(View<float> in, View<float2> out, int w, int h) {
    const int u = blockIdx.x * blockDim.x + threadIdx.x, v = blockIdx.y * blockDim.y + threadIdx.y;
    if (u >= w || v >= h) return;
    const int a = max(u - 1, 0), b = min(u + 1, w - 1), c = max(v - 1, 0), d = min(v + 1, h - 1);
    const float s = in.at(b, c) - in.at(a, c) + 2 * (in.at(b, v) - in.at(a, v)) + in.at(b, d) - in.at(a, d);
    out.at(u, v) = make_float2(in.at(u, v), s / 8);
}

__global__ void clean(View<int16_t> disp, View<uint16_t> conf, View<float> out, int min_conf, float lo, float hi, int w,
                      int h) {
    const int u = blockIdx.x * blockDim.x + threadIdx.x, v = blockIdx.y * blockDim.y + threadIdx.y;
    if (u >= w || v >= h) return;
    const float d = disp.at(u, v) / 32.f;        // the match must lie inside the right picture: d <= u
    out.at(u, v) = conf.at(u, v) >= min_conf && d >= lo && d < hi && d <= u ? d : 0.f;
}

// Keeps a disparity that enough others within 5 px of it agree with (to 1.5 px).
__global__ void support(View<float> in, View<float> out, int need, int w, int h) {
    const int u = blockIdx.x * blockDim.x + threadIdx.x, v = blockIdx.y * blockDim.y + threadIdx.y;
    if (u >= w || v >= h) return;
    const float d = in.at(u, v);
    int n = 0;
    if (d > 0)
        for (int y = max(v - 5, 0); y <= min(v + 5, h - 1); ++y)
            for (int x = max(u - 5, 0); x <= min(u + 5, w - 1); ++x) n += fabsf(in.at(x, y) - d) <= 1.5f;
    out.at(u, v) = n > need ? d : 0.f;
}

__global__ void to_depth(View<float> disp, View<float> out, float fb, int w, int h) {
    const int u = blockIdx.x * blockDim.x + threadIdx.x, v = blockIdx.y * blockDim.y + threadIdx.y;
    if (u >= w || v >= h) return;
    const float d = disp.at(u, v);
    out.at(u, v) = d > 0 ? fb / d : 0.f;
}

// Per pixel: brightness left over after shifting the right picture by the disparity, and the slope there.
__global__ void compare(View<float> left, cudaTextureObject_t right, View<float> disp, View<float2> out, int w, int h) {
    const int u = blockIdx.x * blockDim.x + threadIdx.x, v = blockIdx.y * blockDim.y + threadIdx.y;
    if (u >= w || v >= h) return;
    const float d = disp.at(u, v);
    const float2 r = tex2D<float2>(right, u - d + 0.5f, v + 0.5f);
    out.at(u, v) = make_float2(left.at(u, v) - r.x, r.y);
}

// New disparity from the 9 x 9 pixels around, those of the same surface (within 1.5 px): a flat patch fitted to their
// disparities, plus the least-squares shift that the pictures still ask for, with the windows' mean brightness taken
// out.  Without the patch every pixel moved on its own and noise grew with each round.
__global__ void adjust(View<float> start, View<float> disp, View<float2> diff, View<float> out, int w, int h) {
    const int u = blockIdx.x * blockDim.x + threadIdx.x, v = blockIdx.y * blockDim.y + threadIdx.y;
    if (u >= w || v >= h) return;
    const float d = disp.at(u, v), d0 = start.at(u, v);
    out.at(u, v) = d;
    if (d <= 0) return;
    float n = 0, e = 0, g = 0, gg = 0, ge = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0, z = 0, zx = 0, zy = 0;
    for (int y = max(v - 4, 0); y <= min(v + 4, h - 1); ++y)
        for (int x = max(u - 4, 0); x <= min(u + 4, w - 1); ++x) {
            const float q = disp.at(x, y) - d;   // unknown ones are 0: far from d
            if (fabsf(q) > 1.5f) continue;
            const float2 p = diff.at(x, y);
            const float a = float(x - u), b = float(y - v);
            n += 1;
            e += p.x;
            g += p.y;
            gg += p.y * p.y;
            ge += p.x * p.y;
            sx += a;
            sy += b;
            sxx += a * a;
            sxy += a * b;
            syy += b * b;
            z += q;
            zx += q * a;
            zy += q * b;
        }
    if (n < 12) return;
    const float cx = sx / n, cy = sy / n, A = sxx - sx * cx, B = sxy - sx * cy, C = syy - sy * cy;
    const float p = zx - z * cx, q = zy - z * cy, det = A * C - B * B;
    if (det < 1e-3f * n * n) return;
    float now = d + z / n - ((C * p - B * q) * cx + (A * q - B * p) * cy) / det;
    const float var = gg - g * g / n;
    if (var > n) now -= (ge - e * g / n) / var;  // else too plain to tell
    out.at(u, v) = fminf(fmaxf(now, d0 - 1.f), d0 + 1.f);
}

}  // namespace

struct StereoGpu::Data {
    int w, h, W, H;
    RectifyMap maps[2];
    cudaStream_t stream = nullptr;
    cudaArray_t input[2] = {};
    cudaTextureObject_t input_tex[2] = {}, right_tex = 0;
    Buffer<float> half[2], start, disp[2];
    Buffer<uint8_t> half8[2];
    Buffer<float2> right, diff;
    Buffer<int16_t> match;
    Buffer<uint16_t> conf;

    ~Data() {
        if (stream) cudaStreamSynchronize(stream);
        for (auto t : {input_tex[0], input_tex[1], right_tex})
            if (t) cudaDestroyTextureObject(t);
        for (auto a : input)
            if (a) cudaFreeArray(a);
        if (stream) cudaStreamDestroy(stream);
    }
};

StereoGpu::StereoGpu(int W, int H, const RectifyMap (&maps)[2]) : d_(new Data) {
    Data &d = *d_;
    d.W = W;
    d.H = H;
    d.w = W / 2;
    d.h = H / 2;
    check(cudaStreamCreate(&d.stream), "stream");
    for (int e = 0; e < 2; ++e) {
        d.maps[e] = maps[e];
        const cudaChannelFormatDesc f = cudaCreateChannelDesc<uint8_t>();
        check(cudaMallocArray(&d.input[e], &f, W, H), "device picture");
        cudaResourceDesc r = {};
        r.resType = cudaResourceTypeArray;
        r.res.array.array = d.input[e];
        d.input_tex[e] = texture(r, cudaReadModeNormalizedFloat, cudaAddressModeBorder);
        d.half[e].create(d.w, d.h);
        d.half8[e].create(d.w, d.h);
        d.disp[e].create(d.w, d.h);
    }
    d.start.create(d.w, d.h);
    d.right.create(d.w, d.h);
    d.diff.create(d.w, d.h);
    d.match.create(d.w, d.h);
    d.conf.create(d.w, d.h);
    cudaResourceDesc r = {};
    r.resType = cudaResourceTypePitch2D;
    r.res.pitch2D.devPtr = d.right.data;
    r.res.pitch2D.desc = cudaCreateChannelDesc<float2>();
    r.res.pitch2D.width = d.w;
    r.res.pitch2D.height = d.h;
    r.res.pitch2D.pitchInBytes = d.right.pitch;
    d.right_tex = texture(r, cudaReadModeElementType, cudaAddressModeClamp);
}

StereoGpu::~StereoGpu() = default;

Plane StereoGpu::grey(int eye) const { return {d_->half8[eye].data, d_->half8[eye].pitch}; }
Plane StereoGpu::disparity() const { return {d_->match.data, d_->match.pitch}; }
Plane StereoGpu::confidence() const { return {d_->conf.data, d_->conf.pitch}; }

void StereoGpu::rectify(const uint8_t *left, size_t left_step, const uint8_t *right, size_t right_step) {
    Data &d = *d_;
    const dim3 block(16, 8), grid((d.w + 15) / 16, (d.h + 7) / 8);
    const uint8_t *img[2] = {left, right};
    const size_t step[2] = {left_step, right_step};
    for (int e = 0; e < 2; ++e) {
        check(cudaMemcpy2DToArrayAsync(d.input[e], 0, 0, img[e], step[e], d.W, d.H, cudaMemcpyHostToDevice, d.stream),
              "upload");
        rectify_half<<<grid, block, 0, d.stream>>>(d.input_tex[e], d.maps[e], d.half[e].view(), d.half8[e].view(), d.w,
                                                   d.h);
    }
    add_slope<<<grid, block, 0, d.stream>>>(d.half[1].view(), d.right.view(), d.w, d.h);
    check(cudaStreamSynchronize(d.stream), "rectify");
}

void StereoGpu::finish(int min_confidence, int min_support, float lo, float hi, int rounds, float fb, float *depth,
                       uint8_t *left) {
    Data &d = *d_;
    const dim3 block(16, 8), grid((d.w + 15) / 16, (d.h + 7) / 8);
    clean<<<grid, block, 0, d.stream>>>(d.match.view(), d.conf.view(), d.disp[0].view(), min_confidence, lo, hi, d.w, d.h);
    support<<<grid, block, 0, d.stream>>>(d.disp[0].view(), d.start.view(), min_support, d.w, d.h);
    View<float> now = d.start.view();
    for (int k = 0; k < rounds; ++k) {
        const View<float> next = d.disp[k % 2].view();
        compare<<<grid, block, 0, d.stream>>>(d.half[0].view(), d.right_tex, now, d.diff.view(), d.w, d.h);
        adjust<<<grid, block, 0, d.stream>>>(d.start.view(), now, d.diff.view(), next, d.w, d.h);
        now = next;
    }
    const View<float> z = d.half[1].view();      // not needed any more
    to_depth<<<grid, block, 0, d.stream>>>(now, z, fb, d.w, d.h);
    check(cudaMemcpy2DAsync(depth, d.w * sizeof(float), z.data, z.pitch, d.w * sizeof(float), d.h, cudaMemcpyDeviceToHost,
                            d.stream),
          "download");
    check(cudaMemcpy2DAsync(left, d.w, d.half8[0].data, d.half8[0].pitch, d.w, d.h, cudaMemcpyDeviceToHost, d.stream),
          "download");
    check(cudaStreamSynchronize(d.stream), "finish");
}

}  // namespace p6v
