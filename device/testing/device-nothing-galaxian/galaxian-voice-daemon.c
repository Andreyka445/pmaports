#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <sound/asound.h>

#define CCCI_PCM_TX 5
#define MSG_A2M_SPH_ON  0x2f20
#define MSG_A2M_SPH_OFF 0x2f21

static volatile sig_atomic_t g_running = 1;

static void on_sig(int sig) {
    (void)sig;
    g_running = 0;
}

static void set_mask(struct snd_pcm_hw_params *p, int var, unsigned int bit) {
    struct snd_mask *m = &p->masks[var - SNDRV_PCM_HW_PARAM_FIRST_MASK];
    memset(m, 0, sizeof(*m));
    m->bits[bit / 32] = 1U << (bit % 32);
}

static void set_interval(struct snd_pcm_hw_params *p, int var, unsigned int min, unsigned int max) {
    struct snd_interval *i = &p->intervals[var - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL];
    memset(i, 0, sizeof(*i));
    i->min = min;
    i->max = max;
    i->integer = 1;
}

static int open_hostless(const char *dev, unsigned int rate) {
    int fd = open(dev, O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        perror(dev);
        return -1;
    }
    struct snd_pcm_hw_params p;
    memset(&p, 0, sizeof(p));
    for (int i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_MASK - SNDRV_PCM_HW_PARAM_FIRST_MASK; i++)
        memset(p.masks[i].bits, 0xff, sizeof(p.masks[i].bits));
    for (int i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; i++) {
        p.intervals[i].min = 0;
        p.intervals[i].max = ~0U;
    }
    p.rmask = ~0U;
    set_mask(&p, SNDRV_PCM_HW_PARAM_ACCESS, SNDRV_PCM_ACCESS_RW_INTERLEAVED);
    set_mask(&p, SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_FORMAT_S16_LE);
    set_mask(&p, SNDRV_PCM_HW_PARAM_SUBFORMAT, SNDRV_PCM_SUBFORMAT_STD);
    set_interval(&p, SNDRV_PCM_HW_PARAM_CHANNELS, 2, 2);
    set_interval(&p, SNDRV_PCM_HW_PARAM_RATE, rate, rate);
    set_interval(&p, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, 1024, 1024);
    set_interval(&p, SNDRV_PCM_HW_PARAM_PERIODS, 4, 4);

    if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &p) < 0) {
        perror("HW_PARAMS");
        close(fd);
        return -1;
    }
    if (ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) < 0) {
        perror("PREPARE");
        close(fd);
        return -1;
    }
    if (dev[strlen(dev) - 1] == 99 && ioctl(fd, SNDRV_PCM_IOCTL_START) < 0) {
        perror("START");
        close(fd);
        return -1;
    }
    return fd;
}

struct ccci_hdr {
    uint32_t data0;
    uint32_t data1;
    uint32_t channel;
    uint32_t reserved;
} __attribute__((packed));

static void drain_ccci_aud(int aud_fd) {
    uint8_t buf[4096];
    for (;;) {
        ssize_t n = read(aud_fd, buf, sizeof(buf));
        if (n <= 0)
            break;
        if (n >= (ssize_t)sizeof(struct ccci_hdr)) {
            struct ccci_hdr *h = (struct ccci_hdr *)buf;
            fprintf(stderr, "ccci_aud RX len=%zd d0=0x%08x d1=0x%08x ch=0x%08x res=0x%08x\n",
                    n, h->data0, h->data1, h->channel, h->reserved);
        }
    }
}

static void send_sph_on(int aud_fd) {
    uint8_t pkt[22 + 128];
    memset(pkt, 0, sizeof(pkt));
    uint16_t plen = 128;
    uint32_t d0 = 0;
    uint32_t d1 = plen + 6;
    uint32_t ch = CCCI_PCM_TX;
    uint32_t res = ((uint32_t)MSG_A2M_SPH_ON << 16) | (plen + 6);
    uint16_t magic = 0xa2a2;
    uint16_t param = 0x19;

    memcpy(pkt + 0, &d0, 4);
    memcpy(pkt + 4, &d1, 4);
    memcpy(pkt + 8, &ch, 4);
    memcpy(pkt + 12, &res, 4);
    memcpy(pkt + 16, &magic, 2);
    memcpy(pkt + 18, &param, 2);
    memcpy(pkt + 20, &plen, 2);
    /* sph_info_t (128 bytes starting at pkt + 22):
     * [5]  = 1 (ap_sample_rate != 0)
     * [20] = ap_sample_rate (48000)
     * [24] = md_sample_rate (48000)
     */
    uint8_t *info = pkt + 22;
    uint32_t rate = 48000;
    info[2] = 3; /* SPH_SAMPLE_RATE_48K */
    info[5] = 1;
    memcpy(info + 20, &rate, 4);
    memcpy(info + 24, &rate, 4);

    ssize_t w = write(aud_fd, pkt, sizeof(pkt));
    fprintf(stderr, "ccci_aud TX SPH_ON w=%zd errno=%d\n", w, w < 0 ? errno : 0);
}

static void send_sph_off(int aud_fd) {
    struct ccci_hdr pkt = {
        .data0 = 0xffffffffU,
        .data1 = ((uint32_t)MSG_A2M_SPH_OFF << 16),
        .channel = CCCI_PCM_TX,
        .reserved = 0,
    };
    ssize_t w = write(aud_fd, &pkt, sizeof(pkt));
    fprintf(stderr, "ccci_aud TX SPH_OFF w=%zd errno=%d\n", w, w < 0 ? errno : 0);
}

static int find_numids(int ctl_fd, const char **names, unsigned int *numids, int n) {
    struct snd_ctl_elem_list list;
    memset(&list, 0, sizeof(list));
    if (ioctl(ctl_fd, SNDRV_CTL_IOCTL_ELEM_LIST, &list) < 0)
        return -1;
    if (list.count == 0)
        return -1;

    struct snd_ctl_elem_id *pids = calloc(list.count, sizeof(*pids));
    if (!pids)
        return -1;
    list.offset = 0;
    list.space = list.count;
    list.pids = pids;
    if (ioctl(ctl_fd, SNDRV_CTL_IOCTL_ELEM_LIST, &list) < 0) {
        free(pids);
        return -1;
    }

    int found = 0;
    for (int i = 0; i < n; i++)
        numids[i] = 0;

    for (unsigned int i = 0; i < list.used; i++) {
        for (int j = 0; j < n; j++) {
            if (strcmp((const char *)pids[i].name, names[j]) == 0) {
                numids[j] = pids[i].numid;
                found++;
            }
        }
    }
    free(pids);
    return found;
}

static int read_ctl_bool(int ctl_fd, unsigned int numid) {
    if (!numid)
        return 0;
    struct snd_ctl_elem_value val;
    memset(&val, 0, sizeof(val));
    val.id.numid = numid;
    if (ioctl(ctl_fd, SNDRV_CTL_IOCTL_ELEM_READ, &val) < 0)
        return 0;
    return val.value.integer.value[0] != 0;
}

int main(void) {
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    int ctl_fd = -1;
    for (int i = 0; i < 30 && g_running; i++) {
        ctl_fd = open("/dev/snd/controlC0", O_RDWR | O_NONBLOCK);
        if (ctl_fd >= 0)
            break;
        sleep(1);
    }
    if (ctl_fd < 0) {
        perror("/dev/snd/controlC0");
        return 1;
    }

    int sub = 1;
    if (ioctl(ctl_fd, SNDRV_CTL_IOCTL_SUBSCRIBE_EVENTS, &sub) < 0) {
        perror("SUBSCRIBE_EVENTS");
        close(ctl_fd);
        return 1;
    }

    const char *names[3] = {
        "ADDA_DL_CH1 PCM_1_CAP_CH1",
        "I2SOUT4_CH1 PCM_1_CAP_CH1",
        "PCM_1_PB_CH1 ADDA_UL_CH1",
    };
    unsigned int numids[3] = {0, 0, 0};
    int found = find_numids(ctl_fd, names, numids, 3);
    fprintf(stderr, "galaxian-voice-daemon: found=%d (%u, %u, %u)\n",
            found, numids[0], numids[1], numids[2]);

    int aud_fd = -1;
    int pfd = -1, cfd = -1;
    int active = 0;

    while (g_running) {
        int want = read_ctl_bool(ctl_fd, numids[0]) ||
                   read_ctl_bool(ctl_fd, numids[1]) ||
                   read_ctl_bool(ctl_fd, numids[2]);

        if (want && !active) {
            usleep(300000);
            want = read_ctl_bool(ctl_fd, numids[0]) ||
                   read_ctl_bool(ctl_fd, numids[1]) ||
                   read_ctl_bool(ctl_fd, numids[2]);
            if (!want) {
                struct snd_ctl_event ev;
                while (read(ctl_fd, &ev, sizeof(ev)) == sizeof(ev)) {}
                continue;
            }
            fprintf(stderr, "voice route ON -> opening Hostless_Speech + ccci_aud\n");
            pfd = open_hostless("/dev/snd/pcmC0D33p", 48000);
            cfd = open_hostless("/dev/snd/pcmC0D33c", 48000);
            if (aud_fd < 0)
                aud_fd = open("/dev/ccci_aud", O_RDWR | O_NONBLOCK);
            if (aud_fd >= 0) {
                drain_ccci_aud(aud_fd);
                send_sph_on(aud_fd);
            } else {
                perror("/dev/ccci_aud");
            }
            active = 1;
        } else if (!want && active) {
            fprintf(stderr, "voice route OFF -> SPH_OFF + closing Hostless_Speech\n");
            if (aud_fd >= 0) {
                send_sph_off(aud_fd);
                usleep(50000);
                drain_ccci_aud(aud_fd);
            }
            if (pfd >= 0) { close(pfd); pfd = -1; }
            if (cfd >= 0) { close(cfd); cfd = -1; }
            active = 0;
        }

        struct pollfd pfds[2];
        int nfds = 0;
        pfds[nfds].fd = ctl_fd;
        pfds[nfds].events = POLLIN;
        nfds++;
        if (aud_fd >= 0) {
            pfds[nfds].fd = aud_fd;
            pfds[nfds].events = POLLIN;
            nfds++;
        }

        int ret = poll(pfds, nfds, -1);
        if (ret < 0) {
            if (errno == EINTR)
                continue;
            break;
        }
        if (pfds[0].revents & POLLIN) {
            struct snd_ctl_event ev;
            while (read(ctl_fd, &ev, sizeof(ev)) == sizeof(ev)) {
                /* drain ctl events */
            }
        }
        if (nfds > 1 && (pfds[1].revents & POLLIN)) {
            drain_ccci_aud(aud_fd);
        }
    }

    if (active) {
        if (aud_fd >= 0) send_sph_off(aud_fd);
        if (pfd >= 0) close(pfd);
        if (cfd >= 0) close(cfd);
    }
    if (aud_fd >= 0) close(aud_fd);
    close(ctl_fd);
    return 0;
}
