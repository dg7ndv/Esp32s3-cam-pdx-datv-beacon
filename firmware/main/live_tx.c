/* ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
 * Chain of the TS generated on the ESP (see live_tx.h). During the TX core 0 has its interrupts masked and the
 * FreeRTOS tick is stopped: the producer on core 1 waits with esp_rom_delay_us, never with vTaskDelay. */
#include "live_tx.h"

#include <stdio.h>
#include <string.h>
#include "cam_live.h"
#include "dvbs2_enc.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "media_store.h"
#include "overlay.h"
#include "sym_player.h"
#include "ts_mux.h"

typedef struct {
    pdx_s2_t s2;
    pdx_mux_t mux;
    pdx_rf_ring_t *rb;
    uint8_t *field, *tmp;                /* DATA FIELD; symbols of a PLFRAME (plus those left over from the previous one) */
    uint8_t pkt[188];
    uint32_t pkt_pos;                    /* bytes of the current packet already used (188 = to be taken) */
    uint8_t prev_crc;
    uint8_t carry_byte, carry_n;         /* symbols that did not fill a byte at the end of the previous frame */
    volatile bool run, done;
    uint32_t frames, enc_max_us, wait_us;
    /* live video */
    const pdx_live_cfg_t *cfg;
    int fps, kbps;
    bool no_audio;                       /* immagine fissa a SR basso: TS senza audio */
    uint8_t *vbuf[PDX_VQ_LEN];
    uint32_t cam_frames, cam_dropped, cam_enc_max_us, cam_enc_sum_us, cam_bytes;
    const char *cam_err;
} live_t;

#define VBUF_CAP (64u * 1024u)
#define CAM_DELAY_90K 90000u             /* PTS of a frame = multiplexer time + 1 s */

static const char *const VIDEO_NAMES[] = {"test card", "camera", "camera in PiP", "still image"};
const char *pdx_live_video_name(pdx_live_video_t v) { return v <= PDX_LV_IMG ? VIDEO_NAMES[v] : "?"; }

static bool live_video(const pdx_live_cfg_t *c) { return c->video != PDX_LV_ES; }

static void live_overlay(uint8_t *yuyv, int w, int h, void *ctx)
{
    live_t *L = ctx;
    char s[48];
    if (L->cfg->page_n > 0) {
        /* telecontrollo: pagina di testo su fondo scuro, righe da 16 px; le righe con '!' su fascia gialla */
        pdx_ovl_box50(yuyv, w, h, 0, 0, w, h, 16, 128, 128);
        for (int i = 0; i < L->cfg->page_n && i < 11; i++) {
            const char *ln = L->cfg->page[i];
            const int y = 2 + i * 16 + (i >= 2 ? 4 : 0);       /* intestazione e QRK separati dalla tabella */
            if (ln[0] == '!') pdx_ovl_text_band(yuyv, w, h, 0, y, w, ln + 1, 210, 16, 146);
            else pdx_ovl_text(yuyv, w, h, 4, y, ln, 1);
        }
        /* barra dei fotogrammi in fondo, sottile */
        const int x = 6 + (int)((L->cam_frames * 12u) % (unsigned)(w - 24));
        pdx_ovl_box(yuyv, w, h, 0, h - 4, w, 4, 16, 128, 128);
        pdx_ovl_box(yuyv, w, h, x, h - 4, 12, 4, 210, 16, 146);
        return;
    }
    const uint32_t t = (uint32_t)((pdx_mux_now_90k(&L->mux) - L->mux.t0_90k) / 90000u);   /* dall'inizio del segmento */
    const bool reply = L->cfg->qrk1 && L->cfg->qrk1[0];       /* Parrot: risposta a chi è stato ricevuto */
    if (L->cfg->ovl_full) {
        pdx_ovl_text(yuyv, w, h, 6, 4, L->cfg->service, 2);
        const char *loc = L->cfg->locator && L->cfg->locator[0] ? L->cfg->locator : NULL;
        snprintf(s, sizeof(s), "%.3f MHz  SR%u %s%s%s", (double)L->cfg->freq_khz / 1000.0, (unsigned)(L->cfg->sr / 1000u),
                 L->cfg->fec, loc ? "  " : "", loc ? loc : "");
        pdx_ovl_text(yuyv, w, h, 6, 40, s, 1);
    }
    /* 320x180 (06/11): with the reply the telemetry goes next to the callsign, row 60 belongs to the QRK strip */
    if (L->cfg->telem) {
        if (!reply) pdx_ovl_text(yuyv, w, h, 6, L->cfg->ovl_full ? 60 : 4, L->cfg->telem, 1);
        else if (L->cfg->ovl_full) {
            const int tx = 6 + 16 * (int)strlen(L->cfg->service) + 12;
            if (tx + 8 * (int)strlen(L->cfg->telem) <= w - 4) pdx_ovl_text(yuyv, w, h, tx, 12, L->cfg->telem, 1);
        }
    }
    if (reply) {
        /* red strip 58..141: QSO <CALL> (x2) and three QRK lines; the box of the received signal is on the right (pip_x) */
        pdx_ovl_box50(yuyv, w, h, 0, 58, L->cfg->pip_x > 40 ? L->cfg->pip_x - 6 : w, 84, 60, 100, 200);   /* red at 50% */
        pdx_ovl_text(yuyv, w, h, 8, 59, L->cfg->qrk1, 2);
        if (L->cfg->qrk2) pdx_ovl_text(yuyv, w, h, 8, 92, L->cfg->qrk2, 1);
        if (L->cfg->qrk3) pdx_ovl_text(yuyv, w, h, 8, 108, L->cfg->qrk3, 1);
        if (L->cfg->qrk4) pdx_ovl_text(yuyv, w, h, 8, 124, L->cfg->qrk4, 1);
    }
    if (L->cfg->cmd1 && L->cfg->cmd1[0]) {
        /* telecontrollo: il comando in evidenza sotto la fascia del QRK, al posto del contatore */
        pdx_ovl_text_band(yuyv, w, h, 0, 144, w, L->cfg->cmd1, 210, 16, 146);
        if (L->cfg->cmd2 && L->cfg->cmd2[0]) pdx_ovl_text_band(yuyv, w, h, 0, 161, w, L->cfg->cmd2, 210, 16, 146);
        return;
    }
    static const char *const tag[] = {"", "CAM", "PIP", "IMG"};
    snprintf(s, sizeof(s), "%s %05u  T %02u:%02u", tag[L->cfg->video], (unsigned)L->cam_frames, (unsigned)(t / 60u),
             (unsigned)(t % 60u));
    pdx_ovl_text(yuyv, w, h, 6, h - 20, s, 1);
    /* bar that advances one step per frame: a lost frame shows up as a jump */
    const int bw = L->cfg->pip_x > 40 ? L->cfg->pip_x - 6 : w;   /* with the box the bar stops earlier */
    const int x = 6 + (int)((L->cam_frames * 12u) % (unsigned)(bw - 24));
    pdx_ovl_box(yuyv, w, h, 0, h - 26, bw, 4, 16, 128, 128);
    pdx_ovl_box(yuyv, w, h, x, h - 26, 12, 4, 210, 16, 146);
}

/* one live frame into the multiplexer queue; false if there was no room or it failed */
static bool video_step(live_t *L)
{
    if (!pdx_mux_vq_space(&L->mux)) return false;
    pdx_vq_entry_t *e = pdx_mux_vq_slot(&L->mux);
    e->buf = L->vbuf[L->mux.vq_w % PDX_VQ_LEN];
    uint32_t tc = 0, te = 0;
    const uint8_t *bg = L->cfg->bg ? L->cfg->bg + PDX_IMG_HDR : NULL;
    const uint32_t len = pdx_cam_live_frame((pdx_live_src_t)(L->cfg->video - 1), bg, e->buf, VBUF_CAP, live_overlay, L,
                                            &tc, &te);
    if (!len) { L->cam_dropped++; return false; }
    e->len = len;
    /* TS lento: un'immagine I occupa più di 1 s di TS, il PTS va più avanti (3 s) */
    e->pts = pdx_mux_now_90k(&L->mux) + (L->no_audio ? 3u * CAM_DELAY_90K : CAM_DELAY_90K);
    pdx_mux_vq_commit(&L->mux);
    L->cam_frames++;
    L->cam_bytes += len;
    L->cam_enc_sum_us += te;
    if (te > L->cam_enc_max_us) L->cam_enc_max_us = te;
    return true;
}

/* controlli comuni a TX e diagnosi: sorgenti presenti, bitrate compatibile, parametri dell'encoder */
static const char *prepare(live_t *L, const pdx_live_cfg_t *c, double rate)
{
    if (!c->es) return "file ES (audio) assente";
    if (c->video >= PDX_LV_PIP && !c->bg) return "immagine di sfondo assente";
    static char msg[120];
    /* immagine fissa (Parrot, barre dal vivo) a SR sotto 100 kS: senza audio, 2 fps, PSI e PCR più radi (ts_mux) */
    L->no_audio = c->video == PDX_LV_IMG && !c->cam_kbps && rate < 150000.0;
    /* occupazione vera del TS (pacchetti interi, tabelle comprese): oltre il 100% il video arriva sempre più tardi
     * rispetto al suo PTS e i ricevitori dal vivo si fermano fino all'immagine I seguente (blocchi di ~2 s, 30/11/2026);
     * sopra il 95% le immagini I grandi possono arrivare in ritardo: solo avviso */
    double need = pdx_mux_need_bps(c->es, !live_video(c), !L->no_audio, rate);
    if (!live_video(c) && need > rate) {
        snprintf(msg, sizeof(msg), "il file ES richiede %.0f kbit/s di TS, con questo SR e FEC ce ne sono %.0f: "
                 "crearlo per uno SR più basso", need / 1000.0, rate / 1000.0);
        return msg;
    }
    if (!live_video(c) && need > rate * 0.95)
        printf("AVVISO monoscopio al %.0f%% del TS: possibili blocchi del video in ricezione\n", need * 100.0 / rate);
    L->cfg = c;
    if (live_video(c)) {
        L->fps = c->cam_fps ? c->cam_fps : L->no_audio ? 2 : 6;
        /* ciò che resta dopo audio e tabelle (need le comprende), meno il riempimento dell'ultimo pacchetto di ogni
         * fotogramma e un margine per le immagini I più grandi */
        int k = c->cam_kbps ? c->cam_kbps
                            : L->no_audio ? (int)((rate - 25000.0) * 0.6 / 1000.0)
                                          : (int)((rate - need - 10000.0) * 0.75 / 1000.0);
        L->kbps = k > 300 ? 300 : k;
        if (L->kbps < (L->no_audio ? 12 : 60)) return "bitrate troppo basso per il video dal vivo";
        for (int i = 0; i < PDX_VQ_LEN; i++)
            if (!(L->vbuf[i] = heap_caps_malloc(VBUF_CAP, MALLOC_CAP_SPIRAM))) return "memory";
    }
    const char *e = pdx_mux_init(&L->mux, c->es, rate, c->service, c->provider, live_video(c));
    L->mux.no_audio = L->no_audio;
    return e;
}

/* a DATA FIELD from the packet stream with the CRC-8 in place of the sync byte (5.1.4); SYNCD = bits up to the first packet */
static uint16_t next_field(live_t *L)
{
    const uint32_t nb = L->s2.dfl / 8u;
    const uint32_t to_start = (188u - L->pkt_pos) % 188u;
    const uint16_t syncd = to_start < nb ? (uint16_t)(to_start * 8u) : 0xFFFFu;
    uint32_t k = 0;
    while (k < nb) {
        if (L->pkt_pos == 188u) {
            uint8_t raw[188];
            pdx_mux_next(&L->mux, raw);
            L->pkt[0] = L->prev_crc;
            memcpy(L->pkt + 1, raw + 1, 187);
            L->prev_crc = pdx_s2_crc8(raw + 1, 187);
            L->pkt_pos = 0;
        }
        uint32_t n = 188u - L->pkt_pos;
        if (n > nb - k) n = nb - k;
        memcpy(L->field + k, L->pkt + L->pkt_pos, n);
        k += n;
        L->pkt_pos += n;
    }
    return syncd;
}

/* encodes a PLFRAME and puts it into the circular buffer; false if stopped while waiting for space */
static bool produce_frame(live_t *L)
{
    pdx_diag_phase = 1;                                   /* multiplexer + DATA FIELD */
    const uint16_t syncd = next_field(L);
    pdx_diag_phase = 2;                                   /* DVB-S2 encoding */
    const int64_t t0 = esp_timer_get_time();
    L->tmp[0] = L->carry_byte;
    pdx_s2_out_t out = {.buf = L->tmp, .pos = L->carry_n};
    pdx_s2_frame(&L->s2, L->field, syncd, &out);
    const uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
    if (us > L->enc_max_us) L->enc_max_us = us;
    const uint32_t full = out.pos / 4u;
    pdx_rf_ring_t *rb = L->rb;
    const uint32_t mask = rb->size - 1u;
    pdx_diag_phase = 3;                                   /* waiting for space */
    while (rb->size - (rb->w - rb->r) < full) {           /* busy wait: the tick is stopped during the TX */
        if (!L->run) return false;
        esp_rom_delay_us(200);
        L->wait_us += 200;
    }
    pdx_diag_phase = 4;                                   /* copy into the circular buffer */
    uint32_t w = rb->w;
    for (uint32_t i = 0; i < full; i++) rb->buf[(w + i) & mask] = L->tmp[i];
    __asm__ volatile("memw" ::: "memory");
    rb->w = w + full;
    L->carry_byte = L->tmp[full];
    L->carry_n = (uint8_t)(out.pos & 3u);
    L->frames++;
    pdx_diag_phase = 0;
    return true;
}

static void producer(void *arg)
{
    live_t *L = arg;
    if (!live_video(L->cfg)) {
        while (L->run && produce_frame(L)) {}
    } else {
        /* camera and encoder initialized here: camera interrupts and task on core 1 */
        L->cam_err = pdx_cam_live_init(L->fps, L->kbps, L->cfg->video != PDX_LV_IMG);
        const uint32_t need = L->s2.nsym / 4u + 2u;
        while (L->run && !L->cam_err) {
            /* first the symbol buffer full (about 0.4 s), then one frame (about 150 ms) */
            while (L->run && L->rb->size - (L->rb->w - L->rb->r) >= need) produce_frame(L);
            if (!L->run) break;
            if (!video_step(L)) esp_rom_delay_us(500);
        }
    }
    L->done = true;
    vTaskDeleteWithCaps(NULL);
}

static void live_free(live_t *L)
{
    for (int i = 0; i < PDX_VQ_LEN; i++) heap_caps_free(L->vbuf[i]);
    heap_caps_free(L->field);
    heap_caps_free(L->tmp);
    pdx_s2_free(&L->s2);
    heap_caps_free(L);
}

uint32_t pdx_live_play(const pdx_live_cfg_t *c, uint32_t ms, pdx_rf_abort_fn abort_fn, const char **why)
{
    *why = NULL;
    pdx_live_cfg_t mono;                                  /* must live until the end of the TX (L->cfg points here) */
    if (live_video(c) && c->sr > PDX_LIVE_SR_MAX) {
        printf("LIVE %s not available at %u kS (maximum %u kS): standard test card\n", pdx_live_video_name(c->video),
               (unsigned)(c->sr / 1000u), (unsigned)(PDX_LIVE_SR_MAX / 1000u));
        mono = *c;
        mono.video = PDX_LV_ES;
        c = &mono;
    }
    live_t *L = heap_caps_calloc(1, sizeof(live_t), MALLOC_CAP_SPIRAM);
    if (!L) { *why = "memory"; return 0; }
    const char *e = pdx_s2_init(&L->s2, c->fec, c->shortf, c->pilots);
    if (e) { *why = e; heap_caps_free(L); return 0; }
    const double rate = pdx_s2_ts_bitrate(&L->s2, c->sr);
    e = prepare(L, c, rate);
    L->field = heap_caps_malloc(L->s2.dfl / 8u, MALLOC_CAP_SPIRAM);
    L->tmp = heap_caps_calloc(1, L->s2.nsym / 4u + 2u, MALLOC_CAP_SPIRAM);
    if (e || !L->field || !L->tmp) {
        *why = e ? e : "memory";
        live_free(L);
        return 0;
    }
    L->rb = pdx_sym_ring();
    L->rb->w = L->rb->r = 0;
    L->pkt_pos = 188u;
    L->run = true;
    /* large stack (the H.264 encoder needs about 16 KB) and in PSRAM, so as not to use internal RAM */
    xTaskCreatePinnedToCoreWithCaps(producer, "live_s2", 16384, L, 10, NULL, 1, MALLOC_CAP_SPIRAM);
    while (L->rb->w < L->rb->size / 2u && !L->done) vTaskDelay(1);   /* half buffer full before starting */
    if (L->cam_err) {
        *why = L->cam_err;
        L->run = false;
        while (!L->done) vTaskDelay(1);
        live_free(L);
        return 0;
    }
    printf("LIVE TS %.0f bit/s, PLFRAME %u symbols, DATA FIELD %u bits, %u frames ready\n", rate, (unsigned)L->s2.nsym,
           (unsigned)L->s2.dfl, (unsigned)L->frames);
    if (live_video(c)) printf("LIVE video %s: H.264 %dx%d, %d fps, %d kbit/s\n", pdx_live_video_name(c->video), PDX_CAM_W,
                              PDX_CAM_H, L->fps, L->kbps);
    fflush(stdout);
    const uint32_t done_ms = pdx_rf_tx_qpsk_ring(c->amp, c->sr, c->dci, c->dcq, ms, L->rb, abort_fn);
    L->run = false;
    while (!L->done) vTaskDelay(1);
    const pdx_mux_t *m = &L->mux;
    printf("LIVE symbol buffer empty %u times\n", (unsigned)pdx_rf_last_stats()->underruns);
    printf("DIAG late samples per phase: other %u, mux %u, encoding %u, waiting %u, copy %u\n",
           (unsigned)pdx_diag_late[0], (unsigned)pdx_diag_late[1], (unsigned)pdx_diag_late[2],
           (unsigned)pdx_diag_late[3], (unsigned)pdx_diag_late[4]);
    printf("LIVE %u PLFRAME, max encoding %u us, space wait %u ms; TS: video %u, audio %u, null %u packets, "
           "late PES %u, loop turns %u\n", (unsigned)L->frames, (unsigned)L->enc_max_us,
           (unsigned)(L->wait_us / 1000u), (unsigned)m->stats_video, (unsigned)m->stats_audio,
           (unsigned)m->stats_null, (unsigned)m->late, (unsigned)(live_video(c) ? m->a.loop : m->v.loop));
    if (live_video(c))
        printf("LIVE %u frames (%.1f fps), lost %u, average encoding %u ms max %u ms, %.0f kbit/s video\n",
               (unsigned)L->cam_frames, L->cam_frames * 1000.0 / (done_ms ? done_ms : 1), (unsigned)L->cam_dropped,
               (unsigned)(L->cam_frames ? L->cam_enc_sum_us / L->cam_frames / 1000u : 0),
               (unsigned)(L->cam_enc_max_us / 1000u), L->cam_bytes * 8.0 / (done_ms ? done_ms : 1));
    live_free(L);
    return done_ms;
}

/* ------------------------------------------------------------ diagnosis without RF: TS of a live mode */
typedef struct {
    live_t *L;
    uint32_t npk;
    volatile bool done;
} dump_job_t;

static void dump_task(void *arg)
{
    dump_job_t *j = arg;
    live_t *L = j->L;
    L->cam_err = pdx_cam_live_init(L->fps, L->kbps, L->cfg->video != PDX_LV_IMG);
    const double pkt_per_us = L->mux.rate / 1504.0 / 1e6;
    uint32_t sent = 0;
    uint8_t pk[188];
    while (!L->cam_err && sent < j->npk) {
        const int64_t t0 = esp_timer_get_time();
        video_step(L);
        /* the packets the TS would have transmitted during the composition and encoding time */
        uint32_t n = (uint32_t)((esp_timer_get_time() - t0) * pkt_per_us) + 1u;
        for (; n && sent < j->npk; n--, sent++) {
            pdx_mux_next(&L->mux, pk);
            printf("T ");
            for (int k = 0; k < 188; k++) printf("%02x", pk[k]);
            printf("\n");
        }
    }
    pdx_cam_live_release();                 /* encoder creato su questo core: liberato qui */
    j->done = true;
    vTaskDeleteWithCaps(NULL);
}

const char *pdx_live_dump(const pdx_live_cfg_t *c, uint32_t npk)
{
    if (!live_video(c)) return "only for the live modes (camera, PiP, image)";
    live_t *L = heap_caps_calloc(1, sizeof(live_t), MALLOC_CAP_SPIRAM);
    if (!L) return "memory";
    const char *e = pdx_s2_init(&L->s2, c->fec, c->shortf, c->pilots);
    if (!e) e = prepare(L, c, pdx_s2_ts_bitrate(&L->s2, c->sr));
    if (!e) {
        dump_job_t j = {.L = L, .npk = npk};
        xTaskCreatePinnedToCoreWithCaps(dump_task, "live_dump", 16384, &j, 5, NULL, 1, MALLOC_CAP_SPIRAM);
        while (!j.done) vTaskDelay(pdMS_TO_TICKS(10));
        if (L->cam_err) e = L->cam_err;
        printf("DUMP end: %u frames, lost %u, average encoding %u ms, %d kbit/s, video %u, audio %u, null %u, "
               "delay %u\n", (unsigned)L->cam_frames, (unsigned)L->cam_dropped,
               (unsigned)(L->cam_frames ? L->cam_enc_sum_us / L->cam_frames / 1000u : 0), L->kbps,
               (unsigned)L->mux.stats_video, (unsigned)L->mux.stats_audio, (unsigned)L->mux.stats_null,
               (unsigned)L->mux.late);
    }
    live_free(L);
    return e;
}
