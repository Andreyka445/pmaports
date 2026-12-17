#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <dirent.h>
#include <fnmatch.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/stat.h>

#define CCCI_IOC_MD_RESET      0x4300
#define CCCI_IOC_GET_MD_STATE  0x80044301
#define CCCI_IOC_DO_STOP_MD    0x430c
#define CCCI_IOC_DO_START_MD   0x430d

#define CCCI_IOC_CCB_CTRL_LEN          _IOR('C', 62, unsigned int)
#define CCCI_IOC_GET_CCB_CONFIG_LENGTH _IOR('C', 63, unsigned int)
#define CCCI_IOC_GET_CCB_CONFIG        _IOWR('C', 64, struct ccci_ccb_config)
#define CCCI_IOC_CCB_CTRL_INFO         _IOWR('C', 71, struct ccb_ctrl_info)

struct ccci_ccb_config {
    unsigned int user_id;
    unsigned char core_id;
    unsigned int dl_page_size;
    unsigned int ul_page_size;
    unsigned int dl_buff_size;
    unsigned int ul_buff_size;
};

struct ccb_ctrl_info {
    unsigned int user_id;
    unsigned int ctrl_offset;
    unsigned int ctrl_addr;
    unsigned int ctrl_length;
};

#define IPC_RPC_AMMS_DRDI_CONTROL 0x4014
#define RPC_API_RESP_ID           0xFFFF0000U
#define FS_API_RESP_ID            0xFFFF0000U
#define DRDI_SMEM_SIZE            (64 * 1024)

#define FS_CCCI_OP_OPEN           0x1001
#define FS_CCCI_OP_SEEK           0x1002
#define FS_CCCI_OP_READ           0x1003
#define FS_CCCI_OP_WRITE          0x1004
#define FS_CCCI_OP_CLOSE          0x1005
#define FS_CCCI_OP_CLOSEALL       0x1006
#define FS_CCCI_OP_CREATEDIR      0x1007
#define FS_CCCI_OP_REMOVEDIR      0x1008
#define FS_CCCI_OP_GETFILESIZE    0x1009
#define FS_CCCI_OP_SETATTR        0x100a
#define FS_CCCI_OP_RENAME         0x100b
#define FS_CCCI_OP_MOVE           0x100c
#define FS_CCCI_OP_FINDFIRST      0x1012
#define FS_CCCI_OP_FINDNEXT       0x1013
#define FS_CCCI_OP_FINDCLOSE      0x1014
#define FS_CCCI_OP_GETFOLDERSIZE  0x1021
#define FS_CCCI_OP_CMPT_WRITE     0x1024
#define FS_CCCI_OP_GET_DETAIL     0x1026

#define FS_READ_ONLY              0x00000100U
#define FS_CREATE                 0x00010000U
#define FS_CREATE_ALWAYS          0x00020000U
#define FS_FILE_NOT_FOUND         (-9)
#define FS_NO_MORE_FILES          (-16)

struct ccci_header {
    uint32_t data[2];
    uint32_t channel;
    uint32_t reserved;
};

static int md_fd = -1;
static int fs_fd = -1;
static int rpc_fd = -1;
static uint64_t drdi_base_off = 0;
static uint32_t drdi_img_size = 0;
static uint8_t *drdi_smem = NULL;
static uint8_t drdi_count = 0;

static int fs_handles[128];
static struct {
    DIR *dir;
    char base_dir[512];
    char pattern[256];
} find_handles[64];

static const char *drive_map[10] = {
    "/home/user/md_fs/nvdata/md",      /* Z: */
    "/home/user/md_fs/protect_f/md",   /* Y: */
    "/home/user/md_fs/protect_s/md",   /* X: */
    "/lib/firmware",                   /* W: */
    "/home/user/md_fs/nvdata/md_cmn",  /* V: */
    "/home/user/md_fs/mdlpm",          /* U: */
    "/home/user/md_fs/mdota",          /* T: */
    "/home/user/md_fs/nvcfg",          /* S: */
    "/home/user/md_fs/etc_md",         /* R: */
    "/home/user/md_fs/md_de",          /* Q: */
};

static void utf16_to_path(const uint8_t *u16, uint32_t u16_len, char *out, size_t out_sz) {
    char raw[512];
    size_t j = 0;
    for (uint32_t i = 0; i + 1 < u16_len && j + 1 < sizeof(raw); i += 2) {
        uint16_t ch = u16[i] | (u16[i + 1] << 8);
        if (ch == 0) break;
        raw[j++] = (ch == '\\') ? '/' : (char)(ch & 0x7f);
    }
    raw[j] = 0;

    if (j >= 2 && raw[1] == ':') {
        char drv = raw[0];
        if (drv >= 'a' && drv <= 'z') drv -= 32;
        int idx = 'Z' - drv;
        if (idx >= 0 && idx < 10) {
            const char *rest = raw + 2;
            snprintf(out, out_sz, "%s%s%s", drive_map[idx],
                     (rest[0] == '/' ? "" : "/"), rest);
            return;
        }
    }
    snprintf(out, out_sz, "%s", raw);
}

static void find_md1drdi(void) {
    md_fd = open("/dev/disk/by-partlabel/modem_a", O_RDONLY);
    if (md_fd < 0) md_fd = open("/dev/sdc22", O_RDONLY);
    if (md_fd < 0) { perror("open modem_a"); return; }

    uint8_t hdr[512];
    uint64_t off = 0;
    while (pread(md_fd, hdr, sizeof(hdr), off) == sizeof(hdr)) {
        uint32_t magic, dsize;
        memcpy(&magic, hdr, 4);
        memcpy(&dsize, hdr + 4, 4);
        if (magic != 0x58881688U) break;
        char name[33] = {0};
        memcpy(name, hdr + 8, 32);
        if (strcmp(name, "md1drdi") == 0) {
            drdi_base_off = off + 512;
            drdi_img_size = dsize;
            return;
        }
        uint64_t next = ((uint64_t)dsize + 512 + 15) & ~15ULL;
        if (next == 0) break;
        off += next;
    }
}

static void handle_rpc(uint8_t *buf, ssize_t n) {
    if (n < (ssize_t)(sizeof(struct ccci_header) + 8)) return;
    struct ccci_header *hdr = (struct ccci_header *)buf;
    uint32_t op_id, para_num;
    memcpy(&op_id, buf + 16, 4);
    memcpy(&para_num, buf + 20, 4);

    if (op_id == IPC_RPC_AMMS_DRDI_CONTROL && para_num >= 1) {
        uint8_t *in = buf + 28;
        uint8_t cmd = in[0];
        uint8_t seqid = in[1];

        uint8_t reply[64];
        memset(reply, 0, sizeof(reply));
        struct ccci_header *rh = (struct ccci_header *)reply;
        rh->reserved = hdr->reserved;

        uint32_t rop = op_id | RPC_API_RESP_ID;
        uint32_t rpara = 2;
        uint32_t p0_len = 4, p0_val = 0;
        uint32_t p1_len = 8;
        uint8_t p1[8] = {0};

        if (cmd == 1) {
            drdi_count = in[5];
            p1[0] = 0;
            p1[1] = seqid;
            p1[4] = in[4];
            printf("AMMS INIT seqid=%u count=%u\n", seqid, drdi_count);
        } else {
            for (uint8_t i = 0; i < drdi_count; i++) {
                uint32_t src_off, dst_off, csz;
                memcpy(&src_off, in + 8 + i * 12, 4);
                memcpy(&dst_off, in + 12 + i * 12, 4);
                memcpy(&csz, in + 16 + i * 12, 4);
                if (csz > 0 && drdi_smem && md_fd >= 0 &&
                    dst_off + csz <= DRDI_SMEM_SIZE &&
                    src_off + csz <= drdi_img_size) {
                    ssize_t r = pread(md_fd, drdi_smem + dst_off, csz, drdi_base_off + src_off);
                    (void)r;
                }
            }
            p1[0] = 0;
            p1[1] = seqid;
            p1[4] = 0;
            if (in[4] != 0) printf("AMMS COPY done seqid=%u\n", seqid);
        }

        uint32_t total = 44;
        rh->data[1] = total;
        memcpy(reply + 16, &rop, 4);
        memcpy(reply + 20, &rpara, 4);
        memcpy(reply + 24, &p0_len, 4);
        memcpy(reply + 28, &p0_val, 4);
        memcpy(reply + 32, &p1_len, 4);
        memcpy(reply + 36, p1, 8);
        ssize_t w = write(rpc_fd, reply, total);
        (void)w;
    } else if (op_id == 0x4010 && para_num >= 1) {
        uint32_t klen = 0;
        memcpy(&klen, buf + 24, 4);
        char key[256] = {0};
        if (klen > 255) klen = 255;
        memcpy(key, buf + 28, klen);
        const char *val = "";
        int32_t rlen = (int32_t)strlen(val);
        uint32_t vlen = (uint32_t)rlen + 1;
        uint8_t reply[128];
        memset(reply, 0, sizeof(reply));
        struct ccci_header *rh = (struct ccci_header *)reply;
        rh->reserved = hdr->reserved;
        uint32_t rop = op_id | RPC_API_RESP_ID;
        uint32_t rpara = 2;
        uint32_t p0_len = 4;
        uint32_t total = 24 + 8 + 4 + ((vlen + 3) & ~3U);
        rh->data[1] = total;
        memcpy(reply + 16, &rop, 4);
        memcpy(reply + 20, &rpara, 4);
        memcpy(reply + 24, &p0_len, 4);
        memcpy(reply + 28, &rlen, 4);
        memcpy(reply + 32, &vlen, 4);
        memcpy(reply + 36, val, vlen);
        printf("RPC SYS_PROP '%s' -> '%s' (%d)\n", key, val, rlen);
        ssize_t w = write(rpc_fd, reply, total);
        (void)w;
    } else {
        printf("RPC OTHER op_id=0x%x para_num=%u\n", op_id, para_num);
    }
}

static void fs_send_reply(uint32_t reserved, uint32_t op_id, uint32_t para_num,
                          const void **ptrs, const uint32_t *lens) {
    uint32_t total = 16 + 4 + 4;
    for (uint32_t i = 0; i < para_num; i++)
        total += 4 + ((lens[i] + 3) & ~3U);
    uint8_t *reply = calloc(1, total);
    struct ccci_header *rh = (struct ccci_header *)reply;
    rh->data[1] = total;
    rh->reserved = reserved;
    uint32_t rop = op_id | FS_API_RESP_ID;
    memcpy(reply + 16, &rop, 4);
    memcpy(reply + 20, &para_num, 4);
    uint32_t pos = 24;
    for (uint32_t i = 0; i < para_num; i++) {
        memcpy(reply + pos, &lens[i], 4);
        pos += 4;
        if (ptrs[i] && lens[i] > 0) memcpy(reply + pos, ptrs[i], lens[i]);
        pos += (lens[i] + 3) & ~3U;
    }
    uint32_t payload_len = total - 20;
    if (payload_len <= 3456) {
        ssize_t w = write(fs_fd, reply, total);
        if (w != (ssize_t)total)
            printf("FS_WRITE_ERR op=0x%x total=%u w=%zd errno=%d\n", op_id, total, w, errno);
    } else {
        uint8_t frag[3476];
        uint32_t off = 0;
        while (off < payload_len) {
            uint32_t chunk = payload_len - off;
            int more = 0;
            if (chunk > 3456) { chunk = 3456; more = 1; }
            struct ccci_header *fh = (struct ccci_header *)frag;
            fh->data[0] = more ? 0x80000000U : 0;
            fh->data[1] = chunk + 20;
            fh->channel = 0;
            fh->reserved = reserved;
            memcpy(frag + 16, &rop, 4);
            memcpy(frag + 20, reply + 20 + off, chunk);
            ssize_t w = write(fs_fd, frag, chunk + 20);
            if (w != (ssize_t)(chunk + 20))
                printf("FS_FRAG_ERR op=0x%x off=%u chunk=%u w=%zd errno=%d\n", op_id, off, chunk, w, errno);
            off += chunk;
        }
    }
    free(reply);
}

static void fs_send_reply1(uint32_t reserved, uint32_t op_id, int32_t ret_val) {
    const void *ptrs[1] = { &ret_val };
    uint32_t lens[1] = { 4 };
    fs_send_reply(reserved, op_id, 1, ptrs, lens);
}

static void fs_send_reply2(uint32_t reserved, uint32_t op_id, int32_t ret_val, const void *p1, uint32_t p1_len) {
    const void *ptrs[2] = { &ret_val, p1 };
    uint32_t lens[2] = { 4, p1_len };
    fs_send_reply(reserved, op_id, 2, ptrs, lens);
}

static int find_next_entry(int fh, uint8_t *dos_entry, uint8_t *u16_name, uint32_t *u16_len) {
    struct dirent *de;
    while ((de = readdir(find_handles[fh].dir)) != NULL) {
        if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0)
            continue;
        if (find_handles[fh].pattern[0] &&
            strcmp(find_handles[fh].pattern, "*") != 0 &&
            strcmp(find_handles[fh].pattern, "*.*") != 0 &&
            fnmatch(find_handles[fh].pattern, de->d_name, 0) != 0)
            continue;
        char full[768];
        snprintf(full, sizeof(full), "%s/%s", find_handles[fh].base_dir, de->d_name);
        struct stat st;
        memset(&st, 0, sizeof(st));
        stat(full, &st);
        memset(dos_entry, 0, 52);
        uint32_t attr = S_ISDIR(st.st_mode) ? 0x10 : 0x00;
        uint32_t fsz = S_ISDIR(st.st_mode) ? 0 : (uint32_t)st.st_size;
        dos_entry[11] = (uint8_t)attr; /* Attributes */
        dos_entry[12] = 1;             /* NTReserved / valid */
        memcpy(dos_entry + 28, &fsz, 4); /* FileSize (offset 28 in FS_DOSDirEntry) */

        size_t slen = strlen(de->d_name);
        if (slen > 250) slen = 250;
        for (size_t i = 0; i < slen; i++) {
            u16_name[i * 2] = (uint8_t)de->d_name[i];
            u16_name[i * 2 + 1] = 0;
        }
        u16_name[slen * 2] = 0;
        u16_name[slen * 2 + 1] = 0;
        *u16_len = (uint32_t)((slen + 1) * 2);
        return 0;
    }
    return FS_NO_MORE_FILES;
}

static void handle_fs(uint8_t *buf, ssize_t n) {
    if (n < 24) return;
    struct ccci_header *hdr = (struct ccci_header *)buf;
    uint32_t op_id, para_num;
    memcpy(&op_id, buf + 16, 4);
    memcpy(&para_num, buf + 20, 4);
    uint8_t *ptrs[8] = {0};
    uint32_t lens[8] = {0};
    uint32_t pos = 24;
    for (uint32_t i = 0; i < para_num && i < 8 && pos + 4 <= (uint32_t)n; i++) {
        memcpy(&lens[i], buf + pos, 4);
        pos += 4;
        ptrs[i] = buf + pos;
        pos += (lens[i] + 3) & ~3U;
    }
    printf("FS_REQ op=0x%x ch=0x%x para=%u l=[%u,%u,%u]\n",
           op_id, hdr->channel, para_num, lens[0], lens[1], lens[2]);

    switch (op_id) {
    case FS_CCCI_OP_OPEN: {
        char path[512];
        uint32_t flags = 0;
        utf16_to_path(ptrs[0], lens[0], path, sizeof(path));
        if (para_num >= 2 && lens[1] >= 4) memcpy(&flags, ptrs[1], 4);
        int oflags = (flags & FS_READ_ONLY) ? O_RDONLY : O_RDWR;
        if (flags & FS_CREATE) oflags |= O_CREAT;
        if (flags & FS_CREATE_ALWAYS) oflags |= O_CREAT | O_TRUNC;
        int fd = open(path, oflags, 0660);
        int32_t ret = FS_FILE_NOT_FOUND;
        if (fd >= 0) {
            for (int h = 1; h < 128; h++) {
                if (fs_handles[h] < 0) { fs_handles[h] = fd; ret = h; break; }
            }
            if (ret < 0) close(fd);
        }
        printf("FS_OPEN '%s' flags=0x%x -> %d\n", path, flags, ret);
        fs_send_reply1(hdr->reserved, op_id, ret);
        break;
    }
    case FS_CCCI_OP_SEEK: {
        int32_t h = 0, off = 0, whence = 0;
        memcpy(&h, ptrs[0], 4);
        memcpy(&off, ptrs[1], 4);
        memcpy(&whence, ptrs[2], 4);
        int32_t ret = -1;
        if (h > 0 && h < 128 && fs_handles[h] >= 0)
            ret = (int32_t)lseek(fs_handles[h], off, whence);
        fs_send_reply1(hdr->reserved, op_id, ret);
        break;
    }
    case FS_CCCI_OP_READ: {
        int32_t h = 0;
        uint32_t rlen = 0;
        memcpy(&h, ptrs[0], 4);
        memcpy(&rlen, ptrs[1], 4);
        if (rlen > 32768) rlen = 32768;
        uint8_t rbuf[32768];
        int32_t ret = -1;
        if (h > 0 && h < 128 && fs_handles[h] >= 0)
            ret = (int32_t)read(fs_handles[h], rbuf, rlen);
        if (ret >= 0) fs_send_reply2(hdr->reserved, op_id, ret, rbuf, (uint32_t)ret);
        else fs_send_reply2(hdr->reserved, op_id, ret, NULL, 0);
        break;
    }
    case FS_CCCI_OP_WRITE: {
        int32_t h = 0;
        memcpy(&h, ptrs[0], 4);
        uint32_t wlen = lens[1];
        int32_t ret = -1;
        if (h > 0 && h < 128 && fs_handles[h] >= 0)
            ret = (int32_t)write(fs_handles[h], ptrs[1], wlen);
        fs_send_reply1(hdr->reserved, op_id, ret);
        break;
    }
    case FS_CCCI_OP_CLOSE: {
        int32_t h = 0;
        memcpy(&h, ptrs[0], 4);
        if (h > 0 && h < 128 && fs_handles[h] >= 0) {
            close(fs_handles[h]);
            fs_handles[h] = -1;
        }
        fs_send_reply1(hdr->reserved, op_id, 0);
        break;
    }
    case FS_CCCI_OP_CLOSEALL:
        for (int h = 1; h < 128; h++) {
            if (fs_handles[h] >= 0) { close(fs_handles[h]); fs_handles[h] = -1; }
        }
        fs_send_reply1(hdr->reserved, op_id, 0);
        break;
    case FS_CCCI_OP_CREATEDIR: {
        char path[512];
        utf16_to_path(ptrs[0], lens[0], path, sizeof(path));
        mkdir(path, 0770);
        printf("FS_CREATEDIR '%s'\n", path);
        fs_send_reply1(hdr->reserved, op_id, 0);
        break;
    }
    case FS_CCCI_OP_GETFILESIZE: {
        int32_t h = 0;
        memcpy(&h, ptrs[0], 4);
        uint32_t sz = 0;
        int32_t ret = -1;
        struct stat st;
        if (h > 0 && h < 128 && fs_handles[h] >= 0 && fstat(fs_handles[h], &st) == 0) {
            sz = (uint32_t)st.st_size;
            ret = 0;
        }
        fs_send_reply2(hdr->reserved, op_id, ret, &sz, 4);
        break;
    }
    case FS_CCCI_OP_RENAME:
    case FS_CCCI_OP_MOVE: {
        char oldp[512], newp[512];
        utf16_to_path(ptrs[0], lens[0], oldp, sizeof(oldp));
        utf16_to_path(ptrs[1], lens[1], newp, sizeof(newp));
        uint32_t flag = 2;
        if (op_id == FS_CCCI_OP_MOVE && para_num >= 3 && lens[2] >= 4)
            memcpy(&flag, ptrs[2], 4);
        int ret = FS_FILE_NOT_FOUND;
        if (op_id == FS_CCCI_OP_MOVE && (flag & 1) && !(flag & 2)) {
            int sfd = open(oldp, O_RDONLY);
            if (sfd >= 0) {
                int dfd = open(newp, O_WRONLY | O_CREAT | O_TRUNC, 0660);
                if (dfd >= 0) {
                    uint8_t cbuf[4096];
                    ssize_t r;
                    ret = 0;
                    while ((r = read(sfd, cbuf, sizeof(cbuf))) > 0) {
                        if (write(dfd, cbuf, (size_t)r) != r) { ret = -1; break; }
                    }
                    close(dfd);
                }
                close(sfd);
            }
        } else {
            ret = (rename(oldp, newp) == 0) ? 0 : FS_FILE_NOT_FOUND;
        }
        printf("FS_%s '%s' -> '%s' flag=0x%x = %d\n",
               (op_id == FS_CCCI_OP_MOVE) ? "MOVE" : "RENAME", oldp, newp, flag, ret);
        fs_send_reply1(hdr->reserved, op_id, ret);
        break;
    }
    case FS_CCCI_OP_FINDFIRST: {
        char path[512];
        utf16_to_path(ptrs[0], lens[0], path, sizeof(path));
        char dir_path[512], pat[256] = "*";
        char *slash = strrchr(path, '/');
        if (slash) {
            size_t dlen = (size_t)(slash - path);
            if (dlen >= sizeof(dir_path)) dlen = sizeof(dir_path) - 1;
            memcpy(dir_path, path, dlen);
            dir_path[dlen] = 0;
            snprintf(pat, sizeof(pat), "%s", slash + 1);
        } else {
            snprintf(dir_path, sizeof(dir_path), "%s", path);
        }
        int fh = -1;
        DIR *d = opendir(dir_path);
        if (d) {
            for (int i = 1; i < 64; i++) {
                if (!find_handles[i].dir) {
                    find_handles[i].dir = d;
                    snprintf(find_handles[i].base_dir, sizeof(find_handles[i].base_dir), "%s", dir_path);
                    snprintf(find_handles[i].pattern, sizeof(find_handles[i].pattern), "%s", pat);
                    fh = i;
                    break;
                }
            }
            if (fh < 0) closedir(d);
        }
        uint8_t dos_entry[52] = {0};
        uint8_t u16_name[512] = {0};
        uint32_t u16_len = 2;
        int32_t ret = FS_FILE_NOT_FOUND;
        if (fh > 0) {
            ret = find_next_entry(fh, dos_entry, u16_name, &u16_len);
            if (ret == 0) ret = fh;
            else {
                closedir(find_handles[fh].dir);
                find_handles[fh].dir = NULL;
            }
        }
        printf("FS_FINDFIRST '%s' (pat='%s') para=%u lens=[%u,%u,%u,%u] attr=0x%x mask=0x%x maxlen=%u -> %d (u16_len=%u)\n",
               dir_path, pat, para_num, lens[0], lens[1], lens[2], lens[3],
               lens[1] ? ptrs[1][0] : 0, lens[2] ? ptrs[2][0] : 0,
               lens[3] >= 4 ? *(uint32_t *)ptrs[3] : 0, ret, u16_len);
        const void *rp[3] = { &ret, dos_entry, u16_name };
        uint32_t rl[3] = { 4, 52, u16_len };
        fs_send_reply(hdr->reserved, op_id, 3, rp, rl);
        break;
    }
    case FS_CCCI_OP_FINDNEXT: {
        int32_t fh = 0;
        memcpy(&fh, ptrs[0], 4);
        uint8_t dos_entry[52] = {0};
        uint8_t u16_name[512] = {0};
        uint32_t u16_len = 2;
        int32_t ret = FS_NO_MORE_FILES;
        if (fh > 0 && fh < 64 && find_handles[fh].dir)
            ret = find_next_entry(fh, dos_entry, u16_name, &u16_len);
        const void *rp[3] = { &ret, dos_entry, u16_name };
        uint32_t rl[3] = { 4, 52, u16_len };
        fs_send_reply(hdr->reserved, op_id, 3, rp, rl);
        break;
    }
    case FS_CCCI_OP_FINDCLOSE: {
        int32_t fh = 0;
        memcpy(&fh, ptrs[0], 4);
        if (fh > 0 && fh < 64 && find_handles[fh].dir) {
            closedir(find_handles[fh].dir);
            find_handles[fh].dir = NULL;
        }
        fs_send_reply1(hdr->reserved, op_id, 0);
        break;
    }
    case FS_CCCI_OP_GETFOLDERSIZE: {
        char path[512];
        utf16_to_path(ptrs[0], lens[0], path, sizeof(path));
        printf("FS_GETFOLDERSIZE '%s'\n", path);
        fs_send_reply1(hdr->reserved, op_id, 4096);
        break;
    }
    case FS_CCCI_OP_CMPT_WRITE: {
        char path[512];
        utf16_to_path(ptrs[0], lens[0], path, sizeof(path));
        if (para_num >= 3 && lens[2] > 0) {
            if (strstr(path, "nv_boot_trace") || strstr(path, "nv_mini_dump")) {
                printf("MD_LOG: %.*s\n", (int)(lens[2] < 160 ? lens[2] : 160), (char *)ptrs[2]);
            }
        }
        uint32_t op_mask = 0, open_flags = 0, wlen = (para_num >= 3) ? lens[2] : 0;
        int32_t seek_off = 0, seek_whence = 0, ret_val = 0, hd = -1;
        uint32_t actual_written = 0;
        if (para_num >= 2 && lens[1] >= 36) {
            memcpy(&op_mask, ptrs[1], 4);
            memcpy(&open_flags, ptrs[1] + 12, 4);
            memcpy(&seek_off, ptrs[1] + 20, 4);
            memcpy(&seek_whence, ptrs[1] + 24, 4);
            memcpy(&hd, ptrs[1] + 32, 4);
            if (strstr(path, "nv_boot_trace") || strstr(path, "nv_mini_dump")) {
                hd = 1;
                actual_written = wlen;
            } else {
                int fd = -1;
                if (op_mask & 1) {
                    int oflags = (open_flags & FS_READ_ONLY) ? O_RDONLY : O_RDWR;
                    if (open_flags & FS_CREATE) oflags |= O_CREAT;
                    if (open_flags & FS_CREATE_ALWAYS) oflags |= O_CREAT | O_TRUNC;
                    oflags |= O_CREAT;
                    fd = open(path, oflags, 0660);
                    if (fd >= 0) {
                        for (int h = 1; h < 128; h++) {
                            if (fs_handles[h] < 0) { fs_handles[h] = fd; hd = h; break; }
                        }
                        if (hd < 0) { close(fd); fd = -1; }
                    } else {
                        ret_val = FS_FILE_NOT_FOUND;
                    }
                } else if (hd > 0 && hd < 128 && fs_handles[hd] >= 0) {
                    fd = fs_handles[hd];
                } else {
                    ret_val = -1;
                }
                if (fd >= 0) {
                    if (op_mask & 4) lseek(fd, seek_off, seek_whence);
                    if ((op_mask & 0x28) && wlen > 0) {
                        ssize_t w = write(fd, ptrs[2], wlen);
                        if (w >= 0) actual_written = (uint32_t)w;
                    }
                    if (op_mask & 16) {
                        close(fd);
                        if (hd > 0 && hd < 128) fs_handles[hd] = -1;
                    }
                }
                printf("FS_CMPT_WRITE '%s' mask=0x%x flags=0x%x hd=%d wlen=%u -> ret=%d wr=%u\n",
                       path, op_mask, open_flags, hd, wlen, ret_val, actual_written);
            }
        }
        uint32_t p0[2] = { (ret_val == 0) ? op_mask : 0, (uint32_t)ret_val };
        const void *rp[3] = { p0, &hd, &actual_written };
        uint32_t rl[3] = { 8, 4, 4 };
        fs_send_reply(hdr->reserved, op_id, 3, rp, rl);
        break;
    }
    case 0x1025: {
        char path[512];
        utf16_to_path(ptrs[0], lens[0], path, sizeof(path));
        struct stat st;
        int64_t times[3] = {0, 0, 0};
        int32_t ret = FS_FILE_NOT_FOUND;
        if (stat(path, &st) == 0) {
            times[0] = (int64_t)st.st_mtime;
            times[1] = (int64_t)st.st_atime;
            times[2] = (int64_t)st.st_ctime;
            ret = 0;
        }
        printf("FS_GET_TIME '%s' -> %d\n", path, ret);
        fs_send_reply2(hdr->reserved, op_id, ret, times, 24);
        break;
    }
    case FS_CCCI_OP_GET_DETAIL: { /* 0x1026 = FS_CCCI_OP_CMPT_READ_EX */
        char path[512];
        utf16_to_path(ptrs[0], lens[0], path, sizeof(path));
        uint32_t op_mask = 0, read_len = 0, file_size = 0, open_flags = 0;
        int32_t seek_off = 0, seek_whence = 0, seek_pos = 0, ret_val = 0, hd = -1;
        uint8_t rbuf[32768];
        uint32_t actual_read = 0;
        if (para_num >= 2 && lens[1] >= 44) {
            memcpy(&op_mask, ptrs[1], 4);
            memcpy(&open_flags, ptrs[1] + 12, 4);
            memcpy(&seek_off, ptrs[1] + 20, 4);
            memcpy(&seek_whence, ptrs[1] + 24, 4);
            memcpy(&read_len, ptrs[1] + 32, 4);
            memcpy(&hd, ptrs[1] + 40, 4);
            if (read_len > 32768) read_len = 32768;

            int fd = -1;
            if (op_mask & 1) {
                int oflags = (open_flags & FS_READ_ONLY) ? O_RDONLY : O_RDWR;
                fd = open(path, oflags);
                if (fd >= 0) {
                    for (int h = 1; h < 128; h++) {
                        if (fs_handles[h] < 0) { fs_handles[h] = fd; hd = h; break; }
                    }
                    if (hd < 0) { close(fd); fd = -1; }
                } else {
                    ret_val = FS_FILE_NOT_FOUND;
                }
            } else if (hd > 0 && hd < 128 && fs_handles[hd] >= 0) {
                fd = fs_handles[hd];
            } else {
                ret_val = -1;
            }

            if (fd >= 0) {
                struct stat st;
                if (fstat(fd, &st) == 0) file_size = (uint32_t)st.st_size;
                if (op_mask & 4) seek_pos = (int32_t)lseek(fd, seek_off, seek_whence);
                if ((op_mask & 8) && read_len > 0) {
                    ssize_t r = read(fd, rbuf, read_len);
                    if (r >= 0) actual_read = (uint32_t)r;
                }
                if (op_mask & 16) {
                    close(fd);
                    if (hd > 0 && hd < 128) fs_handles[hd] = -1;
                }
            }
        }
        printf("FS_CMPT_READ_EX '%s' mask=0x%x off=%d wh=%d hd=%d rlen=%u -> ret=%d fsz=%u rd=%u\n",
               path, op_mask, seek_off, seek_whence, hd, read_len, ret_val, file_size, actual_read);
        uint32_t p0[2] = { (ret_val == 0) ? op_mask : 0, (uint32_t)ret_val };
        const void *rp[5] = { p0, &file_size, &actual_read, rbuf, &hd };
        uint32_t rl[5] = { 8, 4, 4, actual_read, 4 };
        fs_send_reply(hdr->reserved, op_id, 5, rp, rl);
        break;
    }
    case 0x1010: {
        char path[512];
        utf16_to_path(ptrs[0], lens[0], path, sizeof(path));
        struct stat st;
        int32_t ret = (stat(path, &st) == 0) ? 0 : FS_FILE_NOT_FOUND;
        printf("FS_0x1010 '%s' -> %d\n", path, ret);
        fs_send_reply1(hdr->reserved, op_id, ret);
        break;
    }
    default:
        printf("FS_UNKNOWN op_id=0x%x para_num=%u\n", op_id, para_num);
        fs_send_reply1(hdr->reserved, op_id, -1);
        break;
    }
}

static void *rpc_thread(void *arg) {
    uint8_t buf[4096];
    while (1) {
        ssize_t n = read(rpc_fd, buf, sizeof(buf));
        if (n <= 0) {
            if (errno == EINTR) continue;
            break;
        }
        handle_rpc(buf, n);
    }
    return NULL;
}

static uint8_t fs_frag_buf[8][32768];
static uint32_t fs_frag_len[8];
static uint8_t fs_frag_active[8];

static void *fs_thread(void *arg) {
    uint8_t buf[8192];
    while (1) {
        ssize_t n = read(fs_fd, buf, sizeof(buf));
        if (n <= 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (n < 16) continue;
        struct ccci_header *hdr = (struct ccci_header *)buf;
        uint32_t d0 = hdr->data[0];
        uint32_t slot = d0 & 0x3fffffffU;
        if (slot >= 8) slot = 0;
        if (d0 & 0x80000000U) {
            if (!fs_frag_active[slot]) {
                uint32_t cpy = (uint32_t)n;
                if (cpy > sizeof(fs_frag_buf[slot])) cpy = sizeof(fs_frag_buf[slot]);
                memcpy(fs_frag_buf[slot], buf, cpy);
                fs_frag_len[slot] = cpy;
                fs_frag_active[slot] = 1;
            } else if (n > 20) {
                uint32_t cpy = (uint32_t)(n - 20);
                if (fs_frag_len[slot] + cpy > sizeof(fs_frag_buf[slot]))
                    cpy = sizeof(fs_frag_buf[slot]) - fs_frag_len[slot];
                memcpy(fs_frag_buf[slot] + fs_frag_len[slot], buf + 20, cpy);
                fs_frag_len[slot] += cpy;
            }
            continue;
        }
        if (fs_frag_active[slot]) {
            if (n > 20) {
                uint32_t cpy = (uint32_t)(n - 20);
                if (fs_frag_len[slot] + cpy > sizeof(fs_frag_buf[slot]))
                    cpy = sizeof(fs_frag_buf[slot]) - fs_frag_len[slot];
                memcpy(fs_frag_buf[slot] + fs_frag_len[slot], buf + 20, cpy);
                fs_frag_len[slot] += cpy;
            }
            memcpy(fs_frag_buf[slot], buf, 16);
            fs_frag_active[slot] = 0;
            uint32_t flen = fs_frag_len[slot];
            fs_frag_len[slot] = 0;
            handle_fs(fs_frag_buf[slot], (ssize_t)flen);
        } else {
            handle_fs(buf, n);
        }
    }
    return NULL;
}

static void init_ccb_users(void) {
    int cfd = open("/dev/ccci_ccb_ctrl", O_RDWR);
    if (cfd < 0) { perror("open /dev/ccci_ccb_ctrl"); return; }
    unsigned int ccb_len = 0, ctrl_len = 0;
    if (ioctl(cfd, CCCI_IOC_GET_CCB_CONFIG_LENGTH, &ccb_len) < 0 || ccb_len == 0 || ccb_len > 32) {
        perror("GET_CCB_CONFIG_LENGTH");
        close(cfd);
        return;
    }
    struct ccci_ccb_config cfgs[32];
    for (unsigned int i = 0; i < ccb_len; i++) {
        memset(&cfgs[i], 0, sizeof(cfgs[i]));
        cfgs[i].user_id = i;
        ioctl(cfd, CCCI_IOC_GET_CCB_CONFIG, &cfgs[i]);
    }
    if (ioctl(cfd, CCCI_IOC_CCB_CTRL_LEN, &ctrl_len) < 0 || ctrl_len == 0) {
        perror("CCB_CTRL_LEN");
        close(cfd);
        return;
    }
    uint8_t *ctrl = mmap(NULL, ctrl_len, PROT_READ | PROT_WRITE, MAP_SHARED, cfd, 0);
    if (ctrl == MAP_FAILED) {
        perror("mmap ccb_ctrl");
        close(cfd);
        return;
    }
    for (unsigned int uid = 0; uid < 3; uid++) {
        struct ccb_ctrl_info ci = { .user_id = uid };
        if (ioctl(cfd, CCCI_IOC_CCB_CTRL_INFO, &ci) < 0) continue;
        uint8_t *p = ctrl + (ci.ctrl_offset << 6);
        for (unsigned int i = 0; i < ccb_len; i++) {
            if (cfgs[i].user_id != uid) continue;
            if ((size_t)(p - ctrl) + 64 > ctrl_len) break;
            memset(p, 0, 64);
            uint32_t dl_ps = cfgs[i].dl_page_size, dl_bs = cfgs[i].dl_buff_size;
            uint32_t ul_ps = cfgs[i].ul_page_size, ul_bs = cfgs[i].ul_buff_size;
            uint32_t magic = 0xeeff0011U;
            memcpy(p + 20, &dl_ps, 4);
            memcpy(p + 24, &dl_bs, 4);
            memcpy(p + 28, &magic, 4);
            memcpy(p + 52, &ul_ps, 4);
            memcpy(p + 56, &ul_bs, 4);
            memcpy(p + 60, &magic, 4);
            p += 64;
        }
    }
    printf("CCB init done (configs=%u, ctrl_len=%u)\n", ccb_len, ctrl_len);
    munmap(ctrl, ctrl_len);
    close(cfd);
}

int main(int argc, char **argv) {
    setbuf(stdout, NULL);
    prctl(PR_SET_NAME, "ccci_mdinit", 0, 0, 0);
    for (int i = 0; i < 128; i++) fs_handles[i] = -1;

    int daemon = (argc > 1 && strcmp(argv[1], "--daemon") == 0);
    for (int w = 0; w < 20 && access("/dev/ccci_ioctl0", F_OK) != 0; w++)
        usleep(500000);
    find_md1drdi();
    init_ccb_users();

    fs_fd = open("/dev/ccci_fs", O_RDWR);
    if (fs_fd < 0) { perror("open /dev/ccci_fs"); return 1; }

    rpc_fd = open("/dev/ccci_rpc", O_RDWR);
    if (rpc_fd < 0) { perror("open /dev/ccci_rpc"); return 1; }

    drdi_smem = mmap(NULL, DRDI_SMEM_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, rpc_fd, 0);
    if (drdi_smem == MAP_FAILED) drdi_smem = NULL;

    int io_fd = open("/dev/ccci_ioctl0", O_RDWR);
    if (io_fd < 0) { perror("open /dev/ccci_ioctl0"); return 1; }

    unsigned int state = 999;
    if (ioctl(io_fd, CCCI_IOC_GET_MD_STATE, &state) == 0)
        printf("initial md_state=%u\n", state);

    if (state != 0 && state != 1) {
        unsigned int flight = 0;
        printf("calling DO_STOP_MD...\n");
        ioctl(io_fd, CCCI_IOC_DO_STOP_MD, &flight);
        for (int w = 0; w < 20; w++) {
            usleep(500000);
            if (ioctl(io_fd, CCCI_IOC_GET_MD_STATE, &state) == 0 &&
                (state == 0 || state == 1))
                break;
        }
        printf("after DO_STOP_MD md_state=%u\n", state);
    }

    fcntl(fs_fd, F_SETFL, O_NONBLOCK);
    fcntl(rpc_fd, F_SETFL, O_NONBLOCK);
    uint8_t tmp[4096];
    while (read(fs_fd, tmp, sizeof(tmp)) > 0);
    while (read(rpc_fd, tmp, sizeof(tmp)) > 0);
    fcntl(fs_fd, F_SETFL, 0);
    fcntl(rpc_fd, F_SETFL, 0);

    pthread_t t_rpc, t_fs;
    pthread_create(&t_rpc, NULL, rpc_thread, NULL);
    pthread_create(&t_fs, NULL, fs_thread, NULL);

    printf("calling DO_START_MD...\n");
    if (ioctl(io_fd, CCCI_IOC_DO_START_MD, 0) < 0) {
        perror("DO_START_MD");
        return 1;
    }

    for (int i = 0; i < 35; i++) {
        sleep(1);
        if (i % 5 == 4) {
            if (ioctl(io_fd, CCCI_IOC_GET_MD_STATE, &state) == 0)
                printf("t=%ds md_state=%u\n", i + 1, state);
            if (daemon && state == 2) break;
        }
    }
    if (daemon) {
        printf("daemon active (md_state=%u)\n", state);
        while (1) sleep(10);
    }
    return 0;
}
