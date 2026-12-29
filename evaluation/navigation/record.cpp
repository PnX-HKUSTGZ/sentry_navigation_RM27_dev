// Capture only the two XWayland client windows selected by the launcher.
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/extensions/XShm.h>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <sys/prctl.h>
#include <sys/shm.h>
#include <thread>
#include <vector>
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
static volatile sig_atomic_t done = 0, cut = 0;
static constexpr int fps = 30, width = 3840, height = 1200, half = width / 2;
void check(int code) {
  if (code < 0) {
    char msg[256];
    av_strerror(code, msg, sizeof(msg));
    throw std::runtime_error(msg);
  }
}
struct Encoder {
  AVFormatContext *mux = nullptr;
  AVCodecContext *codec = nullptr;
  AVStream *stream = nullptr;
  AVFrame *frame = av_frame_alloc();
  AVPacket *packet = av_packet_alloc();
  Encoder(const std::string &path) {
    check(avformat_alloc_output_context2(&mux, nullptr, "mp4", path.c_str()));
    bool hardware = false;
    auto *h264 = avcodec_find_encoder_by_name("h264_nvenc");
    if (h264 && !std::getenv("RM27_RECORD_CPU"))
      hardware = true;
    else
      h264 = avcodec_find_encoder_by_name("libx264");
    if (!h264)
      throw std::runtime_error("libx264 unavailable");
    stream = avformat_new_stream(mux, nullptr);
    auto configure = [&]() {
      codec = avcodec_alloc_context3(h264);
      codec->width = width;
      codec->height = height;
      codec->pix_fmt = AV_PIX_FMT_YUV420P;
      codec->thread_count = 8;
      codec->framerate = {fps, 1};
      codec->time_base = {1, fps};
      codec->gop_size = 2 * fps;
      codec->max_b_frames = 0; // X11 capture intervals vary. Keep decoding
                               // order equal to display order.
      codec->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
    };
    configure();
    if (hardware) {
      if (av_opt_set(codec->priv_data, "preset", "p3", 0) < 0 ||
          av_opt_set(codec->priv_data, "zerolatency", "1", 0) < 0 ||
          av_opt_set(codec->priv_data, "rc", "constqp", 0) < 0 ||
          av_opt_set(codec->priv_data, "qp", "17", 0) < 0 ||
          avcodec_open2(codec, h264, nullptr) < 0) {
        avcodec_free_context(&codec);
        h264 = avcodec_find_encoder_by_name("libx264");
        if (!h264)
          throw std::runtime_error("No H.264 encoder");
        hardware = false;
        configure();
      }
    }
    if (!hardware) {
      check(av_opt_set(codec->priv_data, "preset", "superfast", 0));
      check(av_opt_set(codec->priv_data, "crf", "17", 0));
      check(avcodec_open2(codec, h264, nullptr));
    }
    std::cout << "ENCODER " << h264->name << " " << width << "x" << height
              << " @" << fps << std::endl;
    stream->time_base = codec->time_base;
    stream->avg_frame_rate = codec->framerate;
    check(avcodec_parameters_from_context(stream->codecpar, codec));
    check(avio_open(&mux->pb, path.c_str(), AVIO_FLAG_WRITE));
    check(av_opt_set(mux->priv_data, "movflags",
                     "frag_keyframe+empty_moov+default_base_moof", 0));
    check(avformat_write_header(mux, nullptr));
    frame->width = width;
    frame->height = height;
    frame->format = codec->pix_fmt;
    check(av_frame_get_buffer(frame, 32));
  }
  void push(AVFrame *f) {
    check(avcodec_send_frame(codec, f));
    for (;;) {
      int rc = avcodec_receive_packet(codec, packet);
      if (rc == AVERROR(EAGAIN) || rc == AVERROR_EOF)
        break;
      check(rc);
      packet->duration = 1;
      av_packet_rescale_ts(packet, codec->time_base, stream->time_base);
      check(av_interleaved_write_frame(mux, packet));
    }
  }
  ~Encoder() {
    av_write_trailer(mux);
    avio_closep(&mux->pb);
    avformat_free_context(mux);
    avcodec_free_context(&codec);
    av_frame_free(&frame);
    av_packet_free(&packet);
  }
};
struct WindowCapture {
  Window id;
  SwsContext *scaler = nullptr;
  Display *display = nullptr;
  XShmSegmentInfo shm{};
  XImage *shared = nullptr;
  bool fallback = false;
  void release() {
    if (!shared)
      return;
    XShmDetach(display, &shm);
    XDestroyImage(shared);
    shmdt(shm.shmaddr);
    shared = nullptr;
  }
  XImage *grab(Display *d, const XWindowAttributes &a) {
    if (shared && (shared->width != a.width || shared->height != a.height))
      release();
    if (!shared && !fallback && XShmQueryExtension(d)) {
      display = d;
      auto *img = XShmCreateImage(d, a.visual, a.depth, ZPixmap, nullptr, &shm,
                                  a.width, a.height);
      if (img) {
        shm.shmid = shmget(IPC_PRIVATE, img->bytes_per_line * img->height,
                           IPC_CREAT | 0600);
        if (shm.shmid >= 0) {
          shm.shmaddr = static_cast<char *>(shmat(shm.shmid, nullptr, 0));
          if (shm.shmaddr != reinterpret_cast<char *>(-1)) {
            img->data = shm.shmaddr;
            shm.readOnly = False;
            if (XShmAttach(d, &shm)) {
              XSync(d, False);
              shared = img;
            } else
              shmdt(shm.shmaddr);
          }
          shmctl(shm.shmid, IPC_RMID, nullptr);
        }
        if (!shared)
          XDestroyImage(img);
      }
      fallback = !shared;
    }
    if (shared) {
      if (XShmGetImage(d, id, shared, 0, 0, AllPlanes))
        return shared;
      release();
      fallback = true;
    }
    return XGetImage(d, id, 0, 0, a.width, a.height, AllPlanes, ZPixmap);
  }
  void capture(Display *d, AVFrame *frame, int offset) {
    XWindowAttributes a{};
    if (!XGetWindowAttributes(d, id, &a) || a.map_state != IsViewable ||
        a.width < 100 || a.height < 100)
      throw std::runtime_error("Window closed or minimized");
    auto *x = grab(d, a);
    if (!x || x->bits_per_pixel != 32)
      throw std::runtime_error("XGetImage failed");
    double scale = std::min(double(half) / a.width, double(height) / a.height);
    int w = int(scale * a.width) & ~1, h = int(scale * a.height) & ~1;
    const uint8_t *src[] = {reinterpret_cast<uint8_t *>(x->data)};
    const int strides[] = {x->bytes_per_line};
    uint8_t *dst[4] = {};
    for (int j = 0; j < 3; j++) {
      const int div = j ? 2 : 1;
      dst[j] = frame->data[j] + ((offset + (half - w) / 2) / div) +
               ((height - h) / 2 / div) * frame->linesize[j];
    }
    scaler = sws_getCachedContext(scaler, a.width, a.height, AV_PIX_FMT_BGRA, w,
                                  h, AV_PIX_FMT_YUV420P, SWS_BILINEAR, nullptr,
                                  nullptr, nullptr);
    if (!scaler)
      throw std::runtime_error("scale failed");
    sws_scale(scaler, src, strides, 0, a.height, dst, frame->linesize);
    if (!shared)
      XDestroyImage(x);
  }
  ~WindowCapture() {
    release();
    sws_freeContext(scaler);
  }
};
int main(int argc, char **argv) {
  if (argc != 4)
    return 2;
  for (int sig : {SIGINT, SIGTERM})
    signal(sig, [](int) { done = 1; });
  signal(SIGUSR1, [](int) { cut = 1; });
  prctl(PR_SET_PDEATHSIG, SIGTERM);
  av_log_set_level(AV_LOG_ERROR);
  auto *d = XOpenDisplay(nullptr);
  if (!d)
    return 3;
  XSetErrorHandler([](Display *, XErrorEvent *) { return 0; });
  WindowCapture gz{std::stoul(argv[1], nullptr, 0)},
      rv{std::stoul(argv[2], nullptr, 0)};
  fs::path out(argv[3]);
  for (auto id : {gz.id, rv.id})
    XResizeWindow(d, id, half, height);
  XSync(d, False);
  std::this_thread::sleep_for(std::chrono::milliseconds(900));
  for (auto id : {gz.id, rv.id}) {
    XWindowAttributes a{};
    XGetWindowAttributes(d, id, &a);
    std::cout << "WINDOW " << id << " " << a.width << "x" << a.height
              << std::endl;
  }
  try {
    for (int part = 1; !done; part++) {
      if (fs::space(out).available < 2ULL * 1024 * 1024 * 1024)
        throw std::runtime_error("Insufficient recording space");
      const std::string file = "part-" + std::to_string(part) + ".mp4";
      cut = 0;
      int64_t prev = -1;
      int frames = 0;
      auto start = Clock::now();
      {
        Encoder enc((out / "current.mp4").string());
        try {
          while (!done && !cut) {
            auto now = Clock::now();
            auto pts = int64_t(
                std::chrono::duration<double>(now - start).count() * fps + .5);
            if (pts <= prev) {
              std::this_thread::sleep_until(
                  start +
                  std::chrono::microseconds(1000000 * (prev + 1) / fps));
              continue;
            }
            if (pts >= fps * 300)
              break;
            check(av_frame_make_writable(enc.frame));
            for (int j = 0; j < 3; j++)
              std::memset(enc.frame->data[j], j ? 128 : 16,
                          enc.frame->linesize[j] * height / (j ? 2 : 1));
            gz.capture(d, enc.frame, 0);
            rv.capture(d, enc.frame, half);
            enc.frame->pts = pts;
            enc.push(enc.frame);
            prev = pts;
            if (++frames == 1) {
              std::cout << "RECORDING " << file << std::endl;
              if (part == 1)
                std::ofstream(out / "started") << getpid() << std::endl;
            }
          }
        } catch (...) {
          enc.push(nullptr);
          throw;
        }
        enc.push(nullptr);
      }
      if (frames) {
        fs::rename(out / "current.mp4", out / file);
        std::cout << "SAVED " << file << " frames=" << frames
                  << " seconds=" << (prev + 1.) / fps << std::endl;
      }
    }
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    return 1;
  }
  gz.release();
  rv.release();
  XCloseDisplay(d);
}
