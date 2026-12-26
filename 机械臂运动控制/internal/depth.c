// Capture one native Z16 frame through Linux UVC, without librealsense.
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#define CHECK(call) do { if ((call) < 0) { perror(#call); return 1; } } while (0)

int main(int argc, char **argv) {
    if (argc != 2) return 1;
    int fd = open(argv[1], O_RDWR | O_NONBLOCK);
    if (fd < 0) { perror(argv[1]); return 1; }
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    struct v4l2_format fmt = {.type = type};
    struct v4l2_pix_format *p = &fmt.fmt.pix;
    p->width = 640;
    p->height = 480;
    p->pixelformat = V4L2_PIX_FMT_Z16;
    CHECK(ioctl(fd, VIDIOC_S_FMT, &fmt));
    if (p->pixelformat != V4L2_PIX_FMT_Z16 || !p->width || !p->height ||
        p->bytesperline < 2 * p->width) {
        fprintf(stderr, "Z16 unavailable\n");
        return 1;
    }
    struct v4l2_requestbuffers req = {.count = 4, .type = type, .memory = V4L2_MEMORY_MMAP};
    CHECK(ioctl(fd, VIDIOC_REQBUFS, &req));
    void *maps[VIDEO_MAX_FRAME];
    size_t sizes[VIDEO_MAX_FRAME];
    if (!req.count || req.count > VIDEO_MAX_FRAME) return 1;
    for (unsigned i = 0; i < req.count; i++) {
        struct v4l2_buffer b = {.type = type, .memory = req.memory, .index = i};
        CHECK(ioctl(fd, VIDIOC_QUERYBUF, &b));
        sizes[i] = b.length;
        maps[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        if (maps[i] == MAP_FAILED) { perror("mmap"); return 1; }
        CHECK(ioctl(fd, VIDIOC_QBUF, &b));
    }
    CHECK(ioctl(fd, VIDIOC_STREAMON, &type));
    for (int i = 0; i < 15; i++) {
        struct pollfd wait = {.fd = fd, .events = POLLIN};
        if (poll(&wait, 1, 2500) <= 0) break;
        struct v4l2_buffer b = {.type = type, .memory = req.memory};
        CHECK(ioctl(fd, VIDIOC_DQBUF, &b));
        if (b.index >= req.count || b.bytesused > sizes[b.index]) return 1;
        if (!(b.flags & V4L2_BUF_FLAG_ERROR) && b.bytesused >= (size_t)p->bytesperline * p->height) {
            unsigned valid = 0;
            double sum = 0;
            for (unsigned y = 0; y < p->height; y++) {
                const unsigned char *row = (unsigned char *)maps[b.index] + y * p->bytesperline;
                for (unsigned x = 0; x < p->width; x++) {
                    unsigned z = row[2*x] | (row[2*x+1] << 8);
                    if (z) { valid++; sum += z; }
                }
            }
            if (valid) {
                printf("Z16 %ux%u frame=%u nonzero=%.2f%% mean_nonzero_raw=%.1f\n",
                       p->width, p->height, b.sequence, 100.0*valid/p->width/p->height, sum/valid);
                CHECK(ioctl(fd, VIDIOC_STREAMOFF, &type));
                return 0;
            }
        }
        CHECK(ioctl(fd, VIDIOC_QBUF, &b));
    }
    fprintf(stderr, "No complete nonzero Z16 frame\n");
    return 1;
}
