#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <fcntl.h>
#include <time.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

/* All ioctl layouts come from the target's kernel headers, never Python ABI guesses. */
typedef struct {
    int fd, held, streaming;
    unsigned count, width, height, format, stride, period_num, period_den;
    void *maps[16];
    size_t lengths[16];
    char error[256];
} Capture;

static int call(int fd, unsigned long op, void *arg) {
    int rc;
    do { rc = ioctl(fd, op, arg); } while (rc < 0 && errno == EINTR);
    return rc;
}
static int fail(Capture *c, const char *op) {
    snprintf(c->error, sizeof(c->error), "%s: %s", op, strerror(errno));
    return -1;
}
static struct v4l2_buffer buffer(unsigned index) {
    struct v4l2_buffer b = {0};
    b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    b.memory = V4L2_MEMORY_MMAP;
    b.index = index;
    return b;
}
void capture_close(Capture *c) {
    if (!c) return;
    if (c->fd >= 0) {
        if (c->streaming) {
            enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            call(c->fd, VIDIOC_STREAMOFF, &type);
        }
        for (unsigned i=0; i<c->count; i++)
            if (c->maps[i] && c->maps[i] != MAP_FAILED) munmap(c->maps[i], c->lengths[i]);
        close(c->fd);
    }
    free(c);
}
Capture *capture_open(const char *path, unsigned width, unsigned height, unsigned format,
                      unsigned fps, char *error, size_t error_len) {
    Capture *c = calloc(1, sizeof(*c));
    if (!c) { snprintf(error, error_len, "allocate capture failed"); return NULL; }
    c->held = -1;
    c->fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (c->fd < 0) { fail(c, "open camera"); goto failed; }
    struct v4l2_capability caps = {0};
    if (call(c->fd, VIDIOC_QUERYCAP, &caps) < 0) { fail(c, "QUERYCAP"); goto failed; }
    unsigned capabilities = (caps.capabilities & V4L2_CAP_DEVICE_CAPS) ? caps.device_caps : caps.capabilities;
    if (!(capabilities & V4L2_CAP_VIDEO_CAPTURE) || !(capabilities & V4L2_CAP_STREAMING)) {
        snprintf(c->error, sizeof(c->error), "device does not support single-plane streaming capture"); goto failed;
    }
    struct v4l2_format f = {0};
    f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    f.fmt.pix.width = width; f.fmt.pix.height = height;
    f.fmt.pix.pixelformat = format; f.fmt.pix.field = V4L2_FIELD_ANY;
    if (call(c->fd, VIDIOC_S_FMT, &f) < 0) { fail(c, "S_FMT"); goto failed; }
    if (f.fmt.pix.pixelformat != format) { snprintf(c->error, sizeof(c->error), "driver rejected requested capture codec"); goto failed; }
    c->width=f.fmt.pix.width; c->height=f.fmt.pix.height; c->format=format; c->stride=f.fmt.pix.bytesperline;
    struct v4l2_streamparm p = {0};
    p.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    p.parm.capture.timeperframe.numerator = 1;
    p.parm.capture.timeperframe.denominator = fps;
    /* Rate is negotiated AFTER the codec; a codec change may reset frame rate. */
    if (call(c->fd, VIDIOC_S_PARM, &p) < 0) { fail(c, "S_PARM"); goto failed; }
    c->period_num=p.parm.capture.timeperframe.numerator; c->period_den=p.parm.capture.timeperframe.denominator;
    struct v4l2_requestbuffers req = {0};
    req.type=V4L2_BUF_TYPE_VIDEO_CAPTURE; req.memory=V4L2_MEMORY_MMAP; req.count=2;
    if (call(c->fd, VIDIOC_REQBUFS, &req) < 0) { fail(c, "REQBUFS"); goto failed; }
    if (!req.count || req.count > 16) { snprintf(c->error, sizeof(c->error), "unexpected buffer count %u", req.count); goto failed; }
    c->count = req.count;
    for (unsigned i=0; i<c->count; i++) {
        struct v4l2_buffer b = buffer(i);
        if (call(c->fd, VIDIOC_QUERYBUF, &b) < 0) { fail(c, "QUERYBUF"); goto failed; }
        c->lengths[i]=b.length;
        c->maps[i]=mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, c->fd, b.m.offset);
        if (c->maps[i] == MAP_FAILED) { fail(c, "mmap"); goto failed; }
        if (call(c->fd, VIDIOC_QBUF, &b) < 0) { fail(c, "QBUF"); goto failed; }
    }
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (call(c->fd, VIDIOC_STREAMON, &type) < 0) { fail(c, "STREAMON"); goto failed; }
    c->streaming=1;
    return c;
failed:
    snprintf(error, error_len, "%s", c->error);
    capture_close(c);
    return NULL;
}
int capture_requeue(Capture *c) {
    if (c->held < 0) return 0;
    struct v4l2_buffer b = buffer((unsigned)c->held);
    if (call(c->fd, VIDIOC_QBUF, &b) < 0) return fail(c, "requeue");
    c->held=-1;
    return 0;
}
/* Returned data is valid only until requeue/next read/close. */
int capture_read(Capture *c, uint8_t **data, size_t *size, uint64_t info[12]) {
    if (capture_requeue(c) < 0) return -1;
    struct pollfd pollfd = {c->fd, POLLIN, 0};
    int rc;
    do { rc=poll(&pollfd, 1, 1000); } while (rc < 0 && errno == EINTR);
    if (rc < 0) return fail(c, "poll");
    if (!rc) return 0;
    struct v4l2_buffer selected=buffer(0);
    if (call(c->fd, VIDIOC_DQBUF, &selected) < 0) {
        if (errno == EAGAIN) return 0;
        return fail(c, "DQBUF");
    }
    c->held=(int)selected.index;
    unsigned skipped=0;
    for (unsigned i=1; i<c->count; i++) {
        struct v4l2_buffer newer=buffer(0);
        if (call(c->fd, VIDIOC_DQBUF, &newer) < 0) {
            if (errno == EAGAIN) break;
            return fail(c, "drain DQBUF");
        }
        if (capture_requeue(c) < 0) return -1;
        selected=newer; c->held=(int)newer.index; skipped++;
    }
    if (selected.index >= c->count || selected.bytesused > c->lengths[selected.index]) {
        snprintf(c->error, sizeof(c->error), "invalid camera buffer bounds"); return -1;
    }
    struct timespec mono;
    clock_gettime(CLOCK_MONOTONIC, &mono);
    info[0]=selected.sequence; info[1]=selected.flags;
    info[2]=(uint64_t)selected.timestamp.tv_sec*1000000000ULL+(uint64_t)selected.timestamp.tv_usec*1000ULL;
    info[3]=(uint64_t)mono.tv_sec*1000000000ULL+(uint64_t)mono.tv_nsec;
    info[4]=c->width; info[5]=c->height; info[6]=c->format; info[7]=skipped;
    info[8]=(selected.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
    unsigned src=selected.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK;
    info[9]=src == V4L2_BUF_FLAG_TSTAMP_SRC_SOE ? 1 : src == V4L2_BUF_FLAG_TSTAMP_SRC_EOF ? 0 : 2;
    info[10]=(selected.flags & V4L2_BUF_FLAG_ERROR) != 0; info[11]=c->stride;
    *data=c->maps[selected.index]; *size=selected.bytesused;
    return 1;
}
void capture_format(Capture *c, uint64_t values[7]) {
    values[0]=c->width; values[1]=c->height; values[2]=c->format; values[3]=c->stride;
    values[4]=c->count; values[5]=c->period_num; values[6]=c->period_den;
}
const char *capture_error(Capture *c) { return c->error; }
