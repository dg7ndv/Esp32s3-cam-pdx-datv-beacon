/* ESP32-S3-CAM_PDX DATV Beacon part 2 - IZ7PDX - GPL-3.0
 * microSD: see sd_store.h. Writes: SDFORMAT CONFERMO (FAT32 + /beacon), upload and deletion of the .bin files in
 * /beacon from the dashboard (always with a temporary file verified before it takes the final name). */
#include "sd_store.h"

#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include "driver/sdmmc_host.h"
#include "esp_heap_caps.h"
#include "esp_vfs_fat.h"
#include "ff.h"
#include "sdmmc_cmd.h"
#include "ts_mux.h"

#define SD_PIN_CMD 38
#define SD_PIN_CLK 39
#define SD_PIN_D0  40

static sdmmc_card_t *card;

bool pdx_sd_mounted(void) { return card != NULL; }

/* card removed and reinserted (30/11: SDINFO gave "sdmmc_read_sectors failed 0x107"): if the mounted card no longer responds
 * it is unmounted, so the next mount starts from scratch */
static void check_alive(void)
{
    if (!card) return;
    if (sdmmc_get_status(card) == ESP_OK) return;
    printf("SD the card does not respond (removed or replaced?): unmounted, new mount\n");
    esp_vfs_fat_sdcard_unmount(PDX_SD_MOUNT, card);
    card = NULL;
}

/* fmt = true only from pdx_sd_format(): if mounting fails (exFAT, NTFS, blank card) the card is formatted */
static const char *mount_with(bool fmt)
{
    if (card) return NULL;
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;              /* 20 MHz: enough, and tolerates short, imperfect wiring */
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1;
    slot.clk = SD_PIN_CLK;
    slot.cmd = SD_PIN_CMD;
    slot.d0 = SD_PIN_D0;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    const esp_vfs_fat_sdmmc_mount_config_t mc = {
        .format_if_mount_failed = fmt,                    /* normally never: the card holds the user's files */
        .max_files = 2,
        .allocation_unit_size = 32 * 1024,                /* 32 KB clusters, like Windows for FAT32 above 32 GB */
    };
    const esp_err_t e = esp_vfs_fat_sdmmc_mount(PDX_SD_MOUNT, &host, &slot, &mc, &card);
    if (e == ESP_OK) return NULL;
    card = NULL;
    if (e == ESP_FAIL) return "file system is not FAT32 (exFAT or NTFS?): format the microSD as FAT32";
    if (e == ESP_ERR_TIMEOUT || e == ESP_ERR_INVALID_RESPONSE) return "no card (or different pins)";
    static char m[48];
    snprintf(m, sizeof(m), "error 0x%x", (unsigned)e);
    return m;
}

const char *pdx_sd_mount(void)
{
    check_alive();
    return mount_with(false);
}

const char *pdx_sd_format(void)
{
    if (card) {                                           /* already FAT: explicit format */
        if (esp_vfs_fat_sdcard_format(PDX_SD_MOUNT, card) != ESP_OK) return "format failed";
    } else {
        const char *why = mount_with(true);               /* the failed mount formats as FAT32 (exFAT off) */
        if (why) return why;
    }
    if (mkdir(PDX_SD_DIR, 0775) && errno != EEXIST) return "folder /beacon not created";
    return NULL;
}

void pdx_sd_space(uint32_t *total_mb, uint32_t *free_mb, char *name, size_t name_n)
{
    *total_mb = *free_mb = 0;
    if (name_n) name[0] = 0;
    if (!card) return;
    *total_mb = (uint32_t)((uint64_t)card->csd.capacity * card->csd.sector_size / (1024u * 1024u));
    if (name_n) snprintf(name, name_n, "%.8s", card->cid.name);
    FATFS *fs;
    DWORD clusters;
    if (f_getfree("0:", &clusters, &fs) == FR_OK)
        *free_mb = (uint32_t)((uint64_t)clusters * fs->csize * 512u / (1024u * 1024u));
}

static void describe(const pdx_es_header_t *h, char *desc, size_t n)
{
    char label[37];
    snprintf(label, sizeof(label), "%.36s", h->label);
    snprintf(desc, n, "%s, %s, loop %.1f s", label, h->vtype == 0x24 ? "H.265" : "H.264", h->loop_ticks / 90000.0);
    for (char *p = desc; *p; p++) if (*p < 32 || *p > 126 || *p == '"' || *p == '\\') *p = '_';   /* safe in JSON */
}

/* the same check on a file already in memory (before the TX) */
static bool check_mem(const uint8_t *d, uint32_t size, char *desc, size_t n)
{
    if (size < sizeof(pdx_es_header_t)) { snprintf(desc, n, "file too short"); return false; }
    pdx_es_header_t h;
    memcpy(&h, d, sizeof(h));
    if (memcmp(h.magic, "PDXES001", 8)) { snprintf(desc, n, "not a PDXES001 test card"); return false; }
    if (!h.nunits || h.data_off < 64u + 16u * h.nunits || h.data_off > size) { snprintf(desc, n, "invalid header"); return false; }
    if (h.vtype != 0x24 && h.vtype != 0x1B) { snprintf(desc, n, "video neither H.265 nor H.264"); return false; }
    for (uint32_t i = 0; i < h.nunits; i++) {
        pdx_es_unit_t u;
        memcpy(&u, d + 64 + 16u * i, sizeof(u));
        if (h.data_off + u.off + u.len > size || u.pts >= h.loop_ticks) { snprintf(desc, n, "invalid table (truncated file?)"); return false; }
    }
    describe(&h, desc, n);
    return true;
}

/* header and unit table read from the file: same rules as media_store.c */
static bool check_file(const char *path, uint32_t size, char *desc, size_t n)
{
    FILE *f = fopen(path, "rb");
    if (!f) { snprintf(desc, n, "unreadable"); return false; }
    pdx_es_header_t h;
    bool ok = fread(&h, 1, sizeof(h), f) == sizeof(h);
    if (!ok || memcmp(h.magic, "PDXES001", 8)) { fclose(f); snprintf(desc, n, "not a PDXES001 test card"); return false; }
    if (!h.nunits || h.data_off < 64u + 16u * h.nunits || h.data_off > size) {
        fclose(f); snprintf(desc, n, "invalid header"); return false;
    }
    if (h.vtype != 0x24 && h.vtype != 0x1B) { fclose(f); snprintf(desc, n, "video neither H.265 nor H.264"); return false; }
    ok = fseek(f, 64, SEEK_SET) == 0;
    for (uint32_t i = 0; ok && i < h.nunits; i++) {
        pdx_es_unit_t u;
        if (fread(&u, 1, sizeof(u), f) != sizeof(u) || h.data_off + u.off + u.len > size || u.pts >= h.loop_ticks) ok = false;
    }
    fclose(f);
    if (!ok) { snprintf(desc, n, "invalid table (truncated file?)"); return false; }
    describe(&h, desc, n);
    return true;
}

int pdx_sd_list(pdx_sd_file_t *out, int max)
{
    if (pdx_sd_mount()) return -1;
    DIR *d = opendir(PDX_SD_DIR);
    if (!d) return 0;                                       /* folder absent: no files */
    int n = 0;
    struct dirent *e;
    char path[sizeof(PDX_SD_DIR) + 2 + 255];
    while (n < max && (e = readdir(d))) {
        const size_t len = strlen(e->d_name);
        if (len < 5 || len >= sizeof(out[n].name) || strcasecmp(e->d_name + len - 4, ".bin")) continue;
        snprintf(path, sizeof(path), "%s/%s", PDX_SD_DIR, e->d_name);
        struct stat st;
        if (stat(path, &st) || !S_ISREG(st.st_mode)) continue;
        pdx_sd_file_t *f = &out[n++];
        snprintf(f->name, sizeof(f->name), "%s", e->d_name);
        for (char *p = f->name; *p; p++) if (*p < 32 || *p > 126 || *p == '"' || *p == '\\') *p = '_';
        f->size = (uint32_t)st.st_size;
        f->valid = check_file(path, f->size, f->desc, sizeof(f->desc));
    }
    closedir(d);
    return n;
}

void pdx_sd_print(void)
{
    const char *why = pdx_sd_mount();
    if (why) { printf("SD ERR %s\n", why); return; }
    uint32_t tot, fr;
    char name[12];
    pdx_sd_space(&tot, &fr, name, sizeof(name));
    printf("SD card %s, %u MB, %u MB free, %s\n", name, (unsigned)tot, (unsigned)fr,
           card->ocr & (1u << 30) ? "SDHC/SDXC" : "SDSC");
    pdx_sd_file_t *files = heap_caps_malloc(PDX_SD_MAX_FILES * sizeof(*files), MALLOC_CAP_SPIRAM);   /* not in internal RAM */
    if (!files) { printf("SD ERR memory\n"); return; }
    const int n = pdx_sd_list(files, PDX_SD_MAX_FILES);
    if (n <= 0) printf("SD no .bin in %s\n", PDX_SD_DIR);
    for (int i = 0; i < n; i++)
        printf("SD %2d %s %s  %.2f MB  %s\n", i + 1, files[i].valid ? "OK " : "NO ", files[i].name,
               files[i].size / 1048576.0, files[i].desc);
    heap_caps_free(files);
}

/* ------------------------------------------------------------------------------------------------ phases 2b/2c */

static bool name_ok(const char *s)
{
    const size_t n = strlen(s);
    if (n < 5 || n > 47 || strcasecmp(s + n - 4, ".bin")) return false;
    for (size_t i = 0; i < n; i++)
        if (s[i] < 32 || s[i] > 126 || s[i] == '"' || s[i] == '\\' || s[i] == '/' || s[i] == '|' || s[i] == ':' ||
            s[i] == '*' || s[i] == '?' || s[i] == '<' || s[i] == '>') return false;
    return true;
}

static uint8_t *load_buf;
static uint32_t load_cap;

const uint8_t *pdx_sd_load(const char *name, uint32_t *size, char *desc, size_t dn)
{
    *size = 0;
    if (dn) desc[0] = 0;
    if (!name_ok(name)) { snprintf(desc, dn, "invalid name"); return NULL; }
    const char *why = pdx_sd_mount();
    if (why) { snprintf(desc, dn, "%s", why); return NULL; }
    char path[sizeof(PDX_SD_DIR) + 2 + 48];
    snprintf(path, sizeof(path), "%s/%s", PDX_SD_DIR, name);
    struct stat st;
    if (stat(path, &st) || !S_ISREG(st.st_mode)) { snprintf(desc, dn, "file absent"); return NULL; }
    if (st.st_size > PDX_SD_FILE_MAX) { snprintf(desc, dn, "file over %u MB", (unsigned)(PDX_SD_FILE_MAX >> 20)); return NULL; }
    /* a single buffer in PSRAM, kept for the following files (allocating and freeing it every time fragments the PSRAM) */
    if (!load_buf || load_cap < (uint32_t)st.st_size) {
        heap_caps_free(load_buf);
        load_cap = ((uint32_t)st.st_size + 0xFFFFu) & ~0xFFFFu;
        load_buf = heap_caps_malloc(load_cap, MALLOC_CAP_SPIRAM);
        if (!load_buf) { load_cap = 0; snprintf(desc, dn, "not enough PSRAM memory"); return NULL; }
    }
    FILE *f = fopen(path, "rb");
    if (!f) { snprintf(desc, dn, "unreadable"); return NULL; }
    const size_t got = fread(load_buf, 1, (size_t)st.st_size, f);
    fclose(f);
    if (got != (size_t)st.st_size) { snprintf(desc, dn, "read incomplete"); return NULL; }
    if (!check_mem(load_buf, (uint32_t)got, desc, dn)) return NULL;
    *size = (uint32_t)got;
    return load_buf;
}

void pdx_sd_release(void)
{
    heap_caps_free(load_buf);
    load_buf = NULL;
    load_cap = 0;
}

static FILE *up_f;
static char up_tmp[sizeof(PDX_SD_DIR) + 16], up_name[48];
static uint32_t up_total, up_done;

const char *pdx_sd_write_begin(const char *name, uint32_t total)
{
    if (up_f) { fclose(up_f); up_f = NULL; remove(up_tmp); }
    if (!name_ok(name)) return "invalid name: .bin, at most 47 characters, no special characters";
    if (total < 64 || total > PDX_SD_FILE_MAX) return "invalid size (maximum 4 MB)";
    const char *why = pdx_sd_mount();
    if (why) return why;
    uint32_t tot, fr;
    pdx_sd_space(&tot, &fr, NULL, 0);
    if ((uint64_t)fr * 1048576u < (uint64_t)total + 1048576u) return "microSD full";
    mkdir(PDX_SD_DIR, 0775);
    snprintf(up_tmp, sizeof(up_tmp), "%s/upload.tmp", PDX_SD_DIR);
    snprintf(up_name, sizeof(up_name), "%s", name);
    up_f = fopen(up_tmp, "wb");
    if (!up_f) return "temporary file not created";
    up_total = total;
    up_done = 0;
    return NULL;
}

const char *pdx_sd_write(const uint8_t *d, uint32_t n)
{
    if (!up_f) return "no upload in progress";
    if (up_done + n > up_total) return "data beyond the announced size";
    if (fwrite(d, 1, n, up_f) != n) return "write to the microSD failed";
    up_done += n;
    return NULL;
}

const char *pdx_sd_write_end(bool ok, char *desc, size_t dn)
{
    if (!up_f) return "no upload in progress";
    const bool closed = fclose(up_f) == 0;
    up_f = NULL;
    if (!ok || !closed || up_done != up_total) { remove(up_tmp); return closed ? "upload incomplete" : "closing the file failed"; }
    if (!check_file(up_tmp, up_total, desc, dn)) { remove(up_tmp); return "the file is not a valid .bin test card"; }
    char path[sizeof(PDX_SD_DIR) + 2 + 48];
    snprintf(path, sizeof(path), "%s/%s", PDX_SD_DIR, up_name);
    remove(path);                                          /* same name: the new one replaces the old one */
    if (rename(up_tmp, path)) { remove(up_tmp); return "rename failed"; }
    return NULL;
}

const char *pdx_sd_delete(const char *name)
{
    if (!name_ok(name)) return "invalid name";
    const char *why = pdx_sd_mount();
    if (why) return why;
    char path[sizeof(PDX_SD_DIR) + 2 + 48];
    snprintf(path, sizeof(path), "%s/%s", PDX_SD_DIR, name);
    return remove(path) ? "file not found" : NULL;
}

int pdx_sd_json(char *b, unsigned n)
{
    const char *why = pdx_sd_mount();
    if (why) return snprintf(b, n, "{\"ok\":false,\"why\":\"%s\",\"files\":[]}", why);
    uint32_t tot, fr;
    char cn[12];
    pdx_sd_space(&tot, &fr, cn, sizeof(cn));
    pdx_sd_file_t *files = heap_caps_malloc(PDX_SD_MAX_FILES * sizeof(*files), MALLOC_CAP_SPIRAM);
    if (!files) return snprintf(b, n, "{\"ok\":false,\"why\":\"memory\",\"files\":[]}");
    const int cnt = pdx_sd_list(files, PDX_SD_MAX_FILES);
    for (char *p = cn; *p; p++) if (*p < 32 || *p > 126 || *p == '"' || *p == '\\') *p = '_';
    int k = snprintf(b, n, "{\"ok\":true,\"card\":\"%s\",\"mb\":%u,\"free\":%u,\"max\":%u,\"files\":[", cn,
                     (unsigned)tot, (unsigned)fr, (unsigned)PDX_SD_FILE_MAX);
    for (int i = 0; i < cnt && (unsigned)k + 200 < n; i++)
        k += snprintf(b + k, n - k, "%s{\"name\":\"%s\",\"size\":%u,\"ok\":%s,\"desc\":\"%s\"}", i ? "," : "",
                      files[i].name, (unsigned)files[i].size, files[i].valid ? "true" : "false", files[i].desc);
    k += snprintf(b + k, n - k, "]}");
    heap_caps_free(files);
    return k;
}
