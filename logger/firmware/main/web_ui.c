#include "web_ui.h"
#include "app_state.h"
#include "board_config.h"
#include "dtc_lookup.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "kwp_catalog.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "tp20_kwp.h"
#include <ctype.h>
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

static const char *TAG = "web_ui";
static esp_netif_t *s_ap_netif = NULL;
static TaskHandle_t s_dns_task = NULL;

/* Lightweight JSON string escaper for diagnostic/error strings */
static int append_json_str(char *dst, int cap, const char *src) {
    if (cap <= 2) return 0;
    int n = 0;
    dst[n++] = '"';
    for (const char *p = src ? src : ""; *p && n < cap - 2; p++) {
        unsigned char c = (unsigned char)*p;
        if (c == '"' || c == '\\') {
            if (n >= cap - 3) break;
            dst[n++] = '\\';
            dst[n++] = (char)c;
        } else if (c == '\n' || c == '\r' || c == '\t') {
            dst[n++] = ' ';
        } else if (c >= 0x20 && c < 0x7F) {
            dst[n++] = (char)c;
        }
    }
    dst[n++] = '"';
    dst[n] = '\0';
    return n;
}

/* Parse a single uncompressed DNS QNAME starting at pkt[12] into lowercased dotted string.
 * Returns offset right after the terminating 0x00 label byte, or -1 if malformed. */
static int dns_parse_qname(const uint8_t *pkt, int len, char *out, int out_sz) {
    int pos = 12;
    int o = 0;
    while (pos < len) {
        uint8_t l = pkt[pos++];
        if (l == 0) {
            if (o < out_sz) out[o] = '\0';
            return pos;
        }
        if ((l & 0xC0) != 0 || pos + l > len) {
            return -1;
        }
        if (o > 0) {
            if (o + 1 >= out_sz) return -1;
            out[o++] = '.';
        }
        if (o + l >= out_sz) return -1;
        for (uint8_t i = 0; i < l; i++) {
            out[o++] = (char)tolower((unsigned char)pkt[pos++]);
        }
    }
    return -1;
}

static bool dns_is_logger_host(const char *qname) {
    return (strcmp(qname, "gli.log") == 0) ||
           (strcmp(qname, "www.gli.log") == 0) ||
           (strcmp(qname, "gli.local") == 0) ||
           (strcmp(qname, "gli") == 0);
}

/* Minimal UDP port-53 DNS responder for SoftAP:
 * resolves gli.log / www.gli.log / gli.local / gli -> AP IP (192.168.4.1),
 * returns empty NOERROR for AAAA on matched hosts to avoid IPv6 stalls,
 * and returns NXDOMAIN for everything else so phones stay cleanly on Wi-Fi. */
static void dns_server_task(void *arg) {
    (void)arg;
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGW(TAG, "DNS socket create failed");
        s_dns_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    int reuse = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    struct sockaddr_in bind_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(53),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        ESP_LOGW(TAG, "DNS bind :53 failed");
        close(sock);
        s_dns_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "DNS responder online on :53 (gli.log / gli.local -> 192.168.4.1)");

    static uint8_t rx[512];
    static uint8_t tx[512];
    while (1) {
        struct sockaddr_in src;
        socklen_t srclen = sizeof(src);
        int len = recvfrom(sock, rx, sizeof(rx), 0, (struct sockaddr *)&src, &srclen);
        if (len < 12) continue;

        /* Ignore responses (QR=1) and empty question packets */
        if ((rx[2] & 0x80) != 0) continue;
        uint16_t qdcount = (uint16_t)((rx[4] << 8) | rx[5]);
        if (qdcount == 0) continue;

        char qname[128] = { 0 };
        int qend = dns_parse_qname(rx, len, qname, sizeof(qname));
        if (qend < 0 || qend + 4 > len) continue;

        uint16_t qtype = (uint16_t)((rx[qend] << 8) | rx[qend + 1]);
        uint16_t qclass = (uint16_t)((rx[qend + 2] << 8) | rx[qend + 3]);
        int qsec_end = qend + 4;
        if (qsec_end > (int)sizeof(tx) - 16) continue;

        uint8_t rd = rx[2] & 0x01;
        bool match = dns_is_logger_host(qname) && (qclass == 1 || qclass == 255);

        /* Copy ID and build header */
        tx[0] = rx[0];
        tx[1] = rx[1];
        tx[4] = 0; tx[5] = 1; /* QDCOUNT = 1 */
        tx[6] = 0; tx[7] = 0; /* ANCOUNT = 0 (updated below) */
        tx[8] = 0; tx[9] = 0; /* NSCOUNT = 0 */
        tx[10] = 0; tx[11] = 0; /* ARCOUNT = 0 */

        memcpy(tx + 12, rx + 12, (size_t)(qsec_end - 12));
        int tx_len = qsec_end;

        if (match && (qtype == 1 || qtype == 255)) {
            esp_netif_ip_info_t ip_info = { 0 };
            uint32_t ip_be = htonl(0xC0A80401U); /* 192.168.4.1 fallback */
            if (s_ap_netif && esp_netif_get_ip_info(s_ap_netif, &ip_info) == ESP_OK && ip_info.ip.addr != 0) {
                ip_be = ip_info.ip.addr;
            }
            tx[2] = (uint8_t)(0x84 | rd); /* QR=1, AA=1 */
            tx[3] = 0x00;                 /* NOERROR */
            tx[7] = 1;                    /* ANCOUNT = 1 */

            /* Compressed name pointer to offset 12, TYPE=A, CLASS=IN, TTL=60s, RDLEN=4 */
            static const uint8_t ans_hdr[12] = {
                0xC0, 0x0C,
                0x00, 0x01,
                0x00, 0x01,
                0x00, 0x00, 0x00, 0x3C,
                0x00, 0x04
            };
            memcpy(tx + tx_len, ans_hdr, sizeof(ans_hdr));
            tx_len += (int)sizeof(ans_hdr);
            memcpy(tx + tx_len, &ip_be, 4);
            tx_len += 4;
        } else if (match && qtype == 28) {
            /* AAAA on matched host -> NOERROR with empty answer */
            tx[2] = (uint8_t)(0x84 | rd);
            tx[3] = 0x00;
        } else {
            /* All other domains -> NXDOMAIN */
            tx[2] = (uint8_t)(0x84 | rd);
            tx[3] = 0x03;
        }

        sendto(sock, tx, (size_t)tx_len, 0, (struct sockaddr *)&src, srclen);
    }
}

/* Self-contained offline mobile UI: multi-tab telemetry, rolling Canvas2D charts,
 * G-force friction circle, GPS sky/signal/breadcrumb map, MED9.1 group/block browser,
 * localStorage presets with JSON export/import, DTC viewer/export, and diagnostics. */
static const char INDEX_HTML[] =
"<!doctype html><html lang=en><head><meta charset=utf-8>"
"<meta name=viewport content='width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no'>"
"<title>Mk5 GLI Logger</title>"
"<style>"
":root{--bg:#0b0f14;--card:#141a22;--subbg:#0d1218;--bd:#2a323e;--tx:#e6edf3;--mu:#8b949e;--ac:#f0883e;--ok:#3fb950;--warn:#d29922;--er:#f85149;--bl:#58a6ff;--cy:#39c5cf}"
"*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}"
"body{margin:0 auto;padding:0 0 24px;font-family:system-ui,-apple-system,Segoe UI,sans-serif;background:var(--bg);color:var(--tx);max-width:720px;font-variant-numeric:tabular-nums}"
".top{position:sticky;top:0;z-index:20;background:rgba(11,15,20,.94);backdrop-filter:blur(8px);border-bottom:1px solid var(--bd);padding:8px 10px 0}"
".brand{display:flex;justify-content:space-between;align-items:center;gap:8px}"
".brand h1{font-size:16px;margin:0;letter-spacing:.01em}.brand small{color:var(--mu);font-weight:500;font-size:11px;margin-left:5px}"
".hpills{display:flex;gap:4px;margin-top:6px;flex-wrap:nowrap}"
".hp{flex:1;text-align:center;font-size:10px;font-weight:700;letter-spacing:.04em;padding:2px 4px;border-radius:5px;border:1px solid var(--bd);background:#1b222c;color:var(--mu)}"
".hp.ok{color:#0b190f;background:var(--ok);border-color:var(--ok)}"
".hp.wn{color:#1a1302;background:var(--warn);border-color:var(--warn)}"
".hp.er{color:#fff;background:#b62324;border-color:var(--er)}"
".tabs{display:flex;gap:2px;margin-top:7px;overflow-x:auto;scrollbar-width:none}"
".tabs::-webkit-scrollbar{display:none}"
".tab{flex:1;min-width:54px;text-align:center;font-size:12px;font-weight:600;color:var(--mu);padding:7px 6px 8px;border:0;border-bottom:2px solid transparent;background:none;cursor:pointer;white-space:nowrap}"
".tab.on{color:var(--tx);border-bottom-color:var(--ac)}"
".wrap{padding:10px}"
".pane{display:none}.pane.on{display:block}"
".badge{font-size:10px;font-weight:700;padding:2px 7px;border-radius:99px;background:#1c232d;border:1px solid var(--bd);color:var(--mu);white-space:nowrap}"
".badge.ok{color:var(--ok);border-color:var(--ok)}.badge.wn{color:var(--warn);border-color:var(--warn)}.badge.er{color:var(--er);border-color:var(--er)}.badge.bl{color:var(--bl);border-color:var(--bl)}"
".card{background:var(--card);border:1px solid var(--bd);border-radius:11px;padding:11px;margin-bottom:10px}"
".card h2{font-size:11px;text-transform:uppercase;letter-spacing:.07em;color:var(--mu);margin:0 0 8px;display:flex;justify-content:space-between;align-items:center;gap:6px}"
".hero{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:8px}"
".hcard{background:var(--subbg);border:1px solid var(--bd);border-radius:9px;padding:9px 10px}"
".hcard .hl{font-size:10px;color:var(--mu);display:flex;justify-content:space-between;align-items:center}"
".hcard .hv{font-size:28px;font-weight:800;line-height:1.1;margin:3px 0 5px;letter-spacing:-.02em}"
".bar{height:8px;border-radius:5px;background:#1f2630;overflow:hidden;position:relative}"
".bar>i{display:block;height:100%;background:var(--bl);width:0%;transition:width .18s linear}"
".bar .mid{position:absolute;top:0;bottom:0;left:33.33%;width:1px;background:#6e7681}"
".grid{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}"
".grid4{display:grid;grid-template-columns:repeat(4,1fr);gap:6px}"
"@media(max-width:420px){.grid4{grid-template-columns:repeat(2,1fr)}}"
".kpi{background:var(--subbg);border:1px solid var(--bd);border-radius:8px;padding:7px 6px;text-align:center}"
".kpi .v{font-size:16px;font-weight:700;line-height:1.15}.kpi .l{font-size:9.5px;color:var(--mu);margin-top:2px;letter-spacing:.03em;text-transform:uppercase}"
".kpi.wide{grid-column:span 2}"
".gmini{display:grid;grid-template-columns:92px 1fr;gap:10px;align-items:center}"
"canvas{display:block;width:100%;background:var(--subbg);border:1px solid var(--bd);border-radius:8px}"
"input[type=text],input[type=number]{width:100%;padding:8px 10px;border-radius:8px;border:1px solid var(--bd);background:var(--subbg);color:var(--tx);font-size:13px}"
"button,a.btn,label.btn{border:1px solid var(--bd);background:#212833;color:var(--tx);padding:6px 10px;border-radius:8px;font-size:12px;font-weight:600;cursor:pointer;text-decoration:none;display:inline-flex;align-items:center;justify-content:center;gap:4px}"
"button.p{background:#1f6feb;border-color:#388bfd;color:#fff}button.d{background:#8e1e23;border-color:var(--er);color:#fff}"
"button.w{background:#9e6a03;border-color:var(--ac);color:#fff}button.sm{padding:4px 8px;font-size:11px}"
".row{display:flex;gap:6px;flex-wrap:wrap;margin-top:7px;align-items:center}"
".pills{display:flex;gap:5px;overflow-x:auto;padding:6px 0 4px;-webkit-overflow-scrolling:touch}"
".pill{white-space:nowrap;font-size:11px;padding:4px 9px;border-radius:99px;border:1px solid var(--bd);background:var(--subbg);color:var(--mu);cursor:pointer}"
".pill.on{background:#1f6feb;border-color:#388bfd;color:#fff}"
".selgrp{border:1px solid var(--bd);border-radius:8px;padding:8px;margin-top:6px;background:var(--subbg)}"
".selhead{display:flex;justify-content:space-between;align-items:center;font-size:13px;font-weight:700;margin-bottom:6px}"
".selhead b{color:var(--ac);font-family:monospace;margin-right:6px}"
".bgrid{display:grid;grid-template-columns:repeat(2,1fr);gap:5px}"
".blk{border:1px solid var(--bd);border-radius:6px;padding:5px 7px;font-size:11px;display:flex;justify-content:space-between;align-items:center;cursor:pointer;background:var(--card);color:var(--mu)}"
".blk.on{border-color:var(--ok);color:var(--tx);background:#122117}"
".blk .bv{font-weight:700;margin-left:6px;color:var(--bl)}"
".catlist{max-height:310px;overflow-y:auto;margin-top:6px;border:1px solid var(--bd);border-radius:8px;background:var(--subbg)}"
".crow{display:flex;justify-content:space-between;align-items:center;padding:7px 9px;border-bottom:1px solid #21262d;cursor:pointer}"
".crow:last-child{border-bottom:0}.crow.sel{background:#13233a}"
".crow .ct{font-size:13px;font-weight:600}.crow .ct b{color:var(--ac);font-family:monospace;margin-right:6px}"
".crow .cb{font-size:11px;color:var(--mu);margin-top:2px}"
".pitem{display:flex;justify-content:space-between;align-items:center;padding:6px 8px;border:1px solid var(--bd);border-radius:8px;margin-top:5px;background:var(--subbg);font-size:12px}"
".dtc{padding:8px 10px;border:1px solid var(--bd);border-radius:8px;margin-top:6px;background:var(--subbg)}"
".dtc-top{display:flex;justify-content:space-between;align-items:center;font-family:monospace;font-size:14px;font-weight:700}"
".dtc-desc{font-size:12px;color:#c9d1d9;margin-top:3px;line-height:1.3}"
".st{font-size:10px;padding:2px 6px;border-radius:4px;background:#21262d;margin-left:4px;font-family:sans-serif;font-weight:600}"
".st.mil{background:#8e1e23;color:#fff}.st.act{background:#9e6a03;color:#fff}.st.sta{background:#1f6feb;color:#fff}"
".msg{font-size:12px;color:var(--mu);margin-top:6px;min-height:15px}"
".sub{font-size:11px;color:var(--mu);margin-top:5px;line-height:1.35}"
".cno{display:grid;grid-template-columns:56px 1fr 48px;gap:7px;align-items:center;margin:5px 0;font-size:12px}"
".cno .cb{height:10px;background:#1f2630;border-radius:5px;position:relative;overflow:hidden}"
".cno .cb>i{display:block;height:100%;width:0%}"
".cno .cb .thr{position:absolute;top:0;bottom:0;left:62.22%;width:2px;background:#e6edf3;opacity:.8}"
".utc{font-size:28px;font-weight:800;font-family:ui-monospace,SFMono-Regular,monospace;letter-spacing:.03em}"
".tbl{width:100%;border-collapse:collapse;font-size:12px}"
".tbl th,.tbl td{padding:6px 6px;border-bottom:1px solid #222a35;text-align:left}"
".tbl th{color:var(--mu);font-size:10px;text-transform:uppercase;letter-spacing:.05em}"
".tbl tr:last-child td{border-bottom:0}"
".leg{display:flex;gap:10px;flex-wrap:wrap;font-size:10.5px;color:var(--mu);margin:0 0 5px}"
".leg i{display:inline-block;width:9px;height:3px;vertical-align:middle;margin-right:4px;border-radius:2px}"
".coord{font-family:ui-monospace,SFMono-Regular,monospace;font-size:13px;background:var(--subbg);border:1px solid var(--bd);border-radius:8px;padding:8px 10px;display:flex;justify-content:space-between;align-items:center;gap:8px}"
"</style></head><body>"

"<div class=top>"
"<div class=brand><h1>Mk5 GLI Logger<small>gli.log</small></h1>"
"<div style='display:flex;gap:5px;align-items:center'>"
"<button class=sm id=ubtn onclick=toggleUnits()>MPH</button>"
"<span id=conn class=badge>connecting</span>"
"</div></div>"
"<div class=hpills>"
"<span id=hp-can class=hp>CAN</span>"
"<span id=hp-imu class=hp>IMU</span>"
"<span id=hp-sd class=hp>SD</span>"
"<span id=hp-gps class=hp>GPS</span>"
"</div>"
"<div class=tabs>"
"<button class='tab on' data-t=live onclick=setTab('live')>Live</button>"
"<button class=tab data-t=charts onclick=setTab('charts')>Charts</button>"
"<button class=tab data-t=gps onclick=setTab('gps')>GPS</button>"
"<button class=tab data-t=blocks onclick=setTab('blocks')>Blocks</button>"
"<button class=tab data-t=dtcs onclick=setTab('dtcs')>DTCs</button>"
"<button class=tab data-t=diag onclick=setTab('diag')>Diag</button>"
"</div></div>"

"<div class=wrap>"

/* ---- TAB 1: LIVE ---- */
"<div id=pane-live class='pane on'>"
"<div class=card><h2>Engine &amp; Boost <span id=rate style='color:var(--bl)'></span></h2>"
"<div class=hero>"
"<div class=hcard><div class=hl><span>ENGINE RPM</span><span id=pk-rpm>PK --</span></div><div class=hv id=rpm>--</div><div class=bar><i id=b-rpm style='background:var(--cy)'></i></div></div>"
"<div class=hcard><div class=hl><span>BOOST PSI</span><span id=pk-bst>PK --</span></div><div class=hv id=bst>--</div><div class=bar><i id=b-bst></i><span class=mid></span></div></div>"
"</div>"
"<div class=grid>"
"<div class=kpi><div class=v id=spd>--</div><div class=l id=spd-l>SPEED MPH</div></div>"
"<div class=kpi><div class=v id=maf>--</div><div class=l>MAF g/s</div></div>"
"<div class=kpi><div class=v id=load>--</div><div class=l>LOAD %</div></div>"
"<div class=kpi><div class=v id=iat>--</div><div class=l>IAT C</div></div>"
"<div class=kpi><div class=v id=clt>--</div><div class=l>COOLANT C</div></div>"
"<div class=kpi><div class=v id=n75>--</div><div class=l>N75 %</div></div>"
"<div class=kpi><div class=v id=spec>--</div><div class=l>SPEC mbar</div></div>"
"<div class=kpi><div class=v id=tim>--</div><div class=l>TIMING deg</div></div>"
"<div class=kpi><div class=v id=inj>--</div><div class=l>INJ ms</div></div>"
"<div class=kpi><div class=v id=ped>--</div><div class=l>PEDAL %</div></div>"
"<div class=kpi><div class=v id=thr>--</div><div class=l>THROTTLE %</div></div>"
"<div class=kpi><div class=v id=vlt>--</div><div class=l>ECU V</div></div>"
"</div></div>"

"<div class=card><h2>6-DoF IMU (ISM330DHCX) &amp; Status <span id=imu-hz-lbl>-- Hz</span></h2>"
"<div class=gmini>"
"<canvas id=cv-gmini width=184 height=184 style='width:92px;height:92px'></canvas>"
"<div class=grid>"
"<div class=kpi><div class=v id=gx>--</div><div class=l>AX g</div></div>"
"<div class=kpi><div class=v id=gy>--</div><div class=l>AY g</div></div>"
"<div class=kpi><div class=v id=gz>--</div><div class=l>AZ g</div></div>"
"<div class=kpi><div class=v id=gt>--</div><div class=l>TOT g</div></div>"
"<div class='kpi wide'><div class=v id=gpk style='color:var(--ac)'>--</div><div class=l>PEAK G (LIVE / HW)</div></div>"
"</div></div>"
"<div class=grid4 style='margin-top:6px'>"
"<div class=kpi><div class=v id=wx>--</div><div class=l>GX deg/s</div></div>"
"<div class=kpi><div class=v id=wy>--</div><div class=l>GY deg/s</div></div>"
"<div class=kpi><div class=v id=wz>--</div><div class=l>GZ deg/s</div></div>"
"<div class=kpi><div class=v id=itmp>--</div><div class=l>IMU C</div></div>"
"</div>"
"<div class=sub id=health>SD: -- | CAN: -- | GPS: -- | DRP: --</div>"
"<div class=row>"
"<button class=w onclick=mark()>Sync Mark</button>"
"<button onclick=resetPeaks()>Reset Peaks</button>"
"<button onclick=setTab('charts')>Open Charts</button>"
"<button onclick=setTab('gps')>Open GPS</button>"
"</div></div>"
"</div>"

/* ---- TAB 2: CHARTS ---- */
"<div id=pane-charts class=pane>"
"<div class=card><h2>Rolling Charts (60s @ 2 Hz) <span id=ch-cnt>0 pts</span></h2>"
"<div class=row style='margin-top:0'>"
"<button id=pausebtn onclick=togglePause()>Pause</button>"
"<button onclick=clearHist()>Clear</button>"
"<button onclick=resetPeaks()>Reset Peaks</button>"
"</div></div>"

"<div class=card><h2>Boost &amp; RPM <span id=ch-bst-cur></span></h2>"
"<div class=leg><span><i style='background:var(--ac)'></i>Boost PSI</span><span><i style='background:var(--warn)'></i>Spec PSI</span><span><i style='background:var(--cy)'></i>RPM</span></div>"
"<canvas id=cv-bst height=150></canvas></div>"

"<div class=card><h2>G-Force Friction Circle <span id=ch-g-cur></span></h2>"
"<div class=leg><span><i style='background:var(--cy)'></i>Trail (10s)</span><span><i style='background:var(--ac)'></i>Current</span><span>1.5g full scale</span></div>"
"<canvas id=cv-gcirc height=240 style='max-width:280px;margin:0 auto'></canvas></div>"

"<div class=card><h2>Accelerometer (Ax / Ay / Az)</h2>"
"<div class=leg><span><i style='background:var(--ok)'></i>Ax (long)</span><span><i style='background:var(--bl)'></i>Ay (lat)</span><span><i style='background:var(--mu)'></i>Az-1g</span></div>"
"<canvas id=cv-imu height=130></canvas></div>"

"<div class=card><h2>Gyroscope (Roll / Pitch / Yaw deg/s)</h2>"
"<div class=leg><span><i style='background:var(--ok)'></i>Gx (roll)</span><span><i style='background:var(--bl)'></i>Gy (pitch)</span><span><i style='background:var(--ac)'></i>Gz (yaw)</span></div>"
"<canvas id=cv-gyr height=130></canvas></div>"

"<div class=card><h2>Speed, Throttle &amp; Pedal</h2>"
"<div class=leg><span><i style='background:var(--bl)'></i><span id=ch-spd-l>Speed MPH</span></span><span><i style='background:var(--ok)'></i>Throttle %</span><span><i style='background:var(--ac)'></i>Pedal %</span></div>"
"<canvas id=cv-spd height=135></canvas></div>"

"<div class=card><h2>IAT, Coolant &amp; Timing</h2>"
"<div class=leg><span><i style='background:var(--er)'></i>Coolant C</span><span><i style='background:var(--ac)'></i>IAT C</span><span><i style='background:var(--cy)'></i>Timing deg</span></div>"
"<canvas id=cv-thm height=130></canvas></div>"
"</div>"

/* ---- TAB 3: GPS ---- */
"<div id=pane-gps class=pane>"
"<div class=card><h2>SEQuRE M10-25Q GPS <span id=g-fix class=badge>--</span></h2>"
"<div style='display:flex;justify-content:space-between;align-items:baseline;gap:8px;flex-wrap:wrap'>"
"<div><div class=utc id=g-utc>--:--:--</div><div class=sub id=g-date>Waiting for GPS time...</div></div>"
"<div style='text-align:right'><span id=g-tlock class=badge>WAIT</span><div class=sub id=g-loc></div></div>"
"</div>"
"<div class=grid4 style='margin-top:9px'>"
"<div class=kpi><div class=v id=g-hacc>--</div><div class=l>hACC m</div></div>"
"<div class=kpi><div class=v id=g-alt>--</div><div class=l id=g-alt-l>ALT m</div></div>"
"<div class=kpi><div class=v id=g-spd>--</div><div class=l id=g-spd-l>SPD MPH</div></div>"
"<div class=kpi><div class=v id=g-hdg>--</div><div class=l>HDG deg</div></div>"
"</div>"
"<div class=sub id=g-meta>iTOW: -- | RX: -- B/s | Baud: --</div></div>"

"<div class=card><h2>Constellations &amp; Signal (Top 4 C/N0) <span id=g-sat>--</span></h2>"
"<div class=grid4 style='margin-bottom:8px'>"
"<div class=kpi><div class=v id=g-cg>0</div><div class=l>GPS</div></div>"
"<div class=kpi><div class=v id=g-ce>0</div><div class=l>GAL</div></div>"
"<div class=kpi><div class=v id=g-cc>0</div><div class=l>BDS</div></div>"
"<div class=kpi><div class=v id=g-cr>0</div><div class=l>GLO</div></div>"
"</div>"
"<div id=g-bars></div>"
"<div class=sub>White tick marks ~28 dB-Hz lock threshold (0..45 dB-Hz scale).</div></div>"

"<div class=card><h2>Relative Breadcrumb Track <span id=g-trk-cnt>0 pts</span></h2>"
"<canvas id=cv-map height=220></canvas>"
"<div class=row><button onclick=clearTrack()>Clear Track</button><span class=sub id=g-trk-span style='margin:0'>Relative meters E/N (no coordinates drawn)</span></div></div>"

"<div class=card><h2>Coordinates (Private)</h2>"
"<div class=coord><span id=g-ll>Hidden (tap Show)</span>"
"<span style='display:flex;gap:5px'><button class=sm id=g-ll-btn onclick=toggleLL()>Show</button><button class=sm onclick=copyLL()>Copy</button></span></div></div>"
"</div>"

/* ---- TAB 4: BLOCKS ---- */
"<div id=pane-blocks class=pane>"
"<div class=card><h2>Selected Groups &amp; Blocks <span id=selcnt>0/6</span></h2>"
"<div id=active></div>"
"<div class=row>"
"<button class=p onclick=applySelection()>Apply &amp; Log</button>"
"<button id=carbtn onclick=toggleCarousel()>Carousel: ON</button>"
"<input id=addnum type=number min=1 max=255 placeholder='Custom # (1-255)' style='width:130px;padding:6px 8px'>"
"<button onclick=addCustom()>+ Add</button>"
"</div><div class=sub id=cinfo>Slow Carousel (~3 Hz): 118, 004, 003, 020, 032, 106, 113</div>"
"<div class=msg id=gmsg>Tap blocks inside a group to toggle logging.</div></div>"

"<div class=card><h2>Presets (Browser Storage)</h2>"
"<div class=row id=builtins></div>"
"<div class=row>"
"<input id=pname type=text placeholder='Preset name (e.g. Track Pull)' style='flex:1'>"
"<button class=p onclick=savePreset()>Save</button>"
"</div>"
"<div id=plist></div>"
"<div class=row>"
"<button onclick=exportPresets()>Export JSON</button>"
"<label class=btn>Import JSON<input id=imp type=file accept='.json,application/json' hidden onchange=importPresets(this)></label>"
"</div><div class=msg id=pmsg></div></div>"

"<div class=card><h2>All Measuring Groups &amp; Blocks <span id=catcnt></span></h2>"
"<input id=q type=text placeholder='Search group #, name, or block (e.g. knock, hpfp, baro, oil)...' oninput=renderCatalog()>"
"<div class=pills id=cats></div>"
"<div class=catlist id=catlist>Loading catalog...</div></div>"
"</div>"

/* ---- TAB 5: DTCS ---- */
"<div id=pane-dtcs class=pane>"
"<div class=card><h2>Fault Codes (01-Engine KWP)</h2>"
"<div class=row>"
"<button class=p onclick=readDtc()>Read &amp; Save</button>"
"<button onclick=saveDtc()>Save to SD</button>"
"<a class=btn href='/api/dtc/csv' download='DTCS.CSV'>Export CSV</a>"
"<button class=d onclick=clearDtc()>Clear</button>"
"</div><div class=msg id=dmsg>Tap Read &amp; Save to query ECU.</div><div class=sub id=dmeta></div><div id=dtcs></div></div>"
"</div>"

/* ---- TAB 6: DIAG ---- */
"<div id=pane-diag class=pane>"
"<div class=card><h2>Subsystem Health <span id=dg-fw class=badge>--</span></h2>"
"<table class=tbl><thead><tr><th>Module</th><th>State</th><th>Detail</th></tr></thead><tbody id=dg-sub></tbody></table>"
"<div class=row><button class=w onclick=mark()>Sync Mark</button><button onclick=resetPeaks()>Reset Peaks</button></div></div>"

"<div class=card><h2>CAN / TWAI &amp; Storage</h2>"
"<div class=grid4>"
"<div class=kpi><div class=v id=dg-chz>--</div><div class=l>CAN Hz</div></div>"
"<div class=kpi><div class=v id=dg-eflg>--</div><div class=l>EFLG</div></div>"
"<div class=kpi><div class=v id=dg-tec>--</div><div class=l>TEC</div></div>"
"<div class=kpi><div class=v id=dg-rec>--</div><div class=l>REC</div></div>"
"<div class=kpi><div class=v id=dg-sdf>--</div><div class=l>SD FREE MB</div></div>"
"<div class=kpi><div class=v id=dg-sdk>--</div><div class=l>FILE KB</div></div>"
"<div class=kpi><div class=v id=dg-drp>--</div><div class=l>DROPS</div></div>"
"<div class=kpi><div class=v id=dg-cli>--</div><div class=l>AP CLI</div></div>"
"</div>"
"<div style='margin-top:9px'><div class=sub style='display:flex;justify-content:space-between;margin:0 0 3px'><span id=dg-ring-l>Ring Buffer</span><span id=dg-psram>--</span></div>"
"<div class=bar><i id=dg-ring-b></i></div></div>"
"<div class=sub id=dg-info>File: -- | Uptime: -- | Marks: --</div>"
"<div class=sub id=dg-cluster>Cluster (17 G002): waiting...</div>"
"<div class=sub id=dg-sync>Sync IRQ: IMU -- • PPS --</div>"
"<div class=sub>URLs: <b>http://gli.log</b> • <b>http://gli.local</b> • <b>http://192.168.4.1</b></div></div>"

"<div class=card><h2>SD Card Logs <span id=lg-cnt>--</span></h2>"
"<div class=row style='margin-top:0'>"
"<button class=p onclick=loadLogs()>Refresh</button>"
"<span class=sub id=lg-free style='margin:0'></span>"
"</div>"
"<div id=lg-list class=sub>Tap Refresh or open Diag tab to load logs.</div></div>"

"<div class=card><h2>Active Group &amp; Carousel Raw Cells</h2>"
"<table class=tbl><thead><tr><th>Grp</th><th>B1</th><th>B2</th><th>B3</th><th>B4</th></tr></thead><tbody id=dg-raw></tbody></table></div>"
"</div>"

"</div>" /* /wrap */

"<script>"
"const PKEY='mk5_gli_presets_v1',UKEY='mk5_gli_metric_v1',MAXH=120,MAXTRK=300;"
"const ST_NM=['NONE','INIT','OK','WAIT','MISS','ERR'];"
"const ST_CL=['','wn','ok','wn','er','er'];"
"const BUILTINS=["
"{name:'Core (Default)',groups:[2,54,115],masks:[15,15,15]},"
"{name:'Boost',groups:[2,115,118],masks:[15,15,15]},"
"{name:'Timing/Knock',groups:[3,20,22,23],masks:[15,15,15,15]},"
"{name:'Fuel/LPFP',groups:[2,101,103,106],masks:[15,15,15,15]},"
"{name:'Lambda/O2',groups:[1,31,32,33],masks:[15,15,15,15]},"
"{name:'Idle/Throttle',groups:[50,54,60,62],masks:[15,15,15,15]},"
"{name:'Cooling',groups:[1,4,112,118],masks:[15,15,15,15]},"
"{name:'Misfire/Cam',groups:[14,15,16,93],masks:[15,15,15,15]},"
"{name:'Boost+Baro',groups:[2,113,115,118],masks:[15,15,15,15]}"
"];"
"let catalog=[],catMap={},catFilter='All',sel=[],liveVals={},initDone=false,carOn=true;"
"let tab='live',metric=localStorage.getItem(UKEY)==='1',paused=false,showLL=false,lastS=null;"
"let pkRpm=0,pkBst=-99,pkG=0,hist=[],trk=[],trkOrig=null;"
"const $=id=>document.getElementById(id);"
"async function api(p,opt){const r=await fetch(p,opt);return r.json();}"
"function pad3(n){return String(n).padStart(3,'0');}"
"function info(g){return catMap[g]||[g,'Custom','Group '+pad3(g),['Blk 1','Blk 2','Blk 3','Blk 4']];}"
"function kph2u(k){return metric?k:k*0.621371;}"
"function m2alt(m){return metric?m:m*3.28084;}"
"function fmtUp(s){s=s|0;const h=Math.floor(s/3600),m=Math.floor((s%3600)/60),sc=s%60;return [h,m,sc].map(x=>String(x).padStart(2,'0')).join(':');}"
"function setTab(t){tab=t;document.querySelectorAll('.tab').forEach(b=>b.classList.toggle('on',b.dataset.t===t));document.querySelectorAll('.pane').forEach(p=>p.classList.toggle('on',p.id==='pane-'+t));if(t==='charts')drawCharts();if(t==='gps')drawMap();if(t==='diag')loadLogs();}"
"function toggleUnits(){metric=!metric;localStorage.setItem(UKEY,metric?'1':'0');updUnitLbl();if(lastS)renderAll(lastS);}"
"function updUnitLbl(){const u=metric?'km/h':'MPH';$('ubtn').textContent=metric?'KM/H':'MPH';$('spd-l').textContent='SPEED '+u;$('g-spd-l').textContent='SPD '+u;$('g-alt-l').textContent=metric?'ALT m':'ALT ft';$('ch-spd-l').textContent='Speed '+u;}"
"function togglePause(){paused=!paused;$('pausebtn').textContent=paused?'Resume':'Pause';$('pausebtn').className=paused?'w':'';}"
"function clearHist(){hist=[];$('ch-cnt').textContent='0 pts';drawCharts();}"
"function clearTrack(){trk=[];trkOrig=null;$('g-trk-cnt').textContent='0 pts';$('g-trk-span').textContent='Relative meters E/N (no coordinates drawn)';drawMap();}"
"function resetPeaks(){pkRpm=0;pkBst=-99;pkG=0;$('pk-rpm').textContent='PK --';$('pk-bst').textContent='PK --';}"
"function toggleLL(){showLL=!showLL;$('g-ll-btn').textContent=showLL?'Hide':'Show';if(lastS)updLL(lastS.gps);}"
"function copyLL(){const g=lastS&&lastS.gps;if(!g||g.fix<2)return;navigator.clipboard&&navigator.clipboard.writeText(g.lat.toFixed(6)+', '+g.lon.toFixed(6));}"
"function updLL(g){if(!g){$('g-ll').textContent='--';return;}if(!showLL){$('g-ll').textContent='Hidden (tap Show)';return;}if(g.fix<2){$('g-ll').textContent='No fix yet';return;}$('g-ll').textContent=g.lat.toFixed(6)+', '+g.lon.toFixed(6);}"
"function setHP(id,st,txt){const el=$(id);el.textContent=txt;el.className='hp '+(ST_CL[st]||'');}"
/* Presets & catalog */
"function getPresets(){try{return JSON.parse(localStorage.getItem(PKEY)||'[]');}catch(e){return [];}}"
"function setPresets(arr){localStorage.setItem(PKEY,JSON.stringify(arr));renderPresets();}"
"function renderBuiltins(){$('builtins').innerHTML=BUILTINS.map((p,i)=>`<button class=sm onclick='loadPresetObj(BUILTINS[${i}],true)'>${p.name}</button>`).join('');}"
"function renderPresets(){const arr=getPresets(),el=$('plist');"
"if(!arr.length){el.innerHTML='<div class=sub>No saved browser presets yet.</div>';return;}"
"el.innerHTML=arr.map((p,i)=>`<div class=pitem><span><b>${p.name}</b> <span class=sub>[${p.groups.map(pad3).join(', ')}]</span></span><span><button class='sm p' onclick='loadSaved(${i})'>Load</button> <button class='sm d' onclick='delPreset(${i})'>Del</button></span></div>`).join('');}"
"function loadSaved(i){const a=getPresets();if(a[i])loadPresetObj(a[i],true);}"
"function loadPresetObj(p,doApply){sel=p.groups.slice(0,6).map((g,i)=>({g:Number(g),m:(p.masks&&p.masks[i])?Number(p.masks[i])&15:15})).filter(x=>x.g>=1&&x.g<=255);renderActive();renderCatalog();if(doApply)applySelection(p.name);}"
"function savePreset(){const nm=$('pname').value.trim(),m=$('pmsg');"
"if(!nm){m.textContent='Enter a preset name first.';return;}if(!sel.length){m.textContent='Select at least 1 group.';return;}"
"const arr=getPresets().filter(x=>x.name!==nm);arr.unshift({name:nm,groups:sel.map(x=>x.g),masks:sel.map(x=>x.m)});"
"setPresets(arr);$('pname').value='';m.textContent='Saved preset \"'+nm+'\" in browser.';}"
"function delPreset(i){const a=getPresets();a.splice(i,1);setPresets(a);}"
"function exportPresets(){const payload={app:'gli_logger',v:1,current:{groups:sel.map(x=>x.g),masks:sel.map(x=>x.m)},presets:getPresets()};"
"const b=new Blob([JSON.stringify(payload,null,2)],{type:'application/json'});"
"const a=document.createElement('a');a.href=URL.createObjectURL(b);a.download='gli-logger-presets.json';a.click();"
"$('pmsg').textContent='Exported gli-logger-presets.json';}"
"function importPresets(inp){const f=inp.files[0];if(!f)return;const r=new FileReader();"
"r.onload=()=>{try{const d=JSON.parse(r.result),m=$('pmsg');"
"let inc=Array.isArray(d)?d:(Array.isArray(d.presets)?d.presets:[]);let cur=getPresets(),added=0;"
"for(const p of inc){if(p&&p.name&&Array.isArray(p.groups)&&p.groups.length){cur=cur.filter(x=>x.name!==p.name);cur.push({name:String(p.name),groups:p.groups.slice(0,6).map(Number),masks:(p.masks||[]).slice(0,6).map(Number)});added++;}}"
"setPresets(cur);if(d.current&&Array.isArray(d.current.groups)&&d.current.groups.length)loadPresetObj(d.current,false);"
"m.textContent=`Imported ${added} preset(s).`;}catch(e){$('pmsg').textContent='Invalid JSON file.';}};r.readAsText(f);inp.value='';}"
"function toggleGroup(g){const idx=sel.findIndex(x=>x.g===g);"
"if(idx>=0){if(sel.length<=1){$('gmsg').textContent='Keep at least 1 group selected.';return;}sel.splice(idx,1);}"
"else{if(sel.length>=6){$('gmsg').textContent='Max 6 active groups (select fewer for higher Hz).';return;}sel.push({g:g,m:15});}"
"renderActive();renderCatalog();}"
"function toggleBlock(g,b){const it=sel.find(x=>x.g===g);if(!it)return;const nm=it.m^(1<<b);if(nm===0){$('gmsg').textContent='Keep at least 1 block enabled per group.';return;}it.m=nm;renderActive();}"
"function addCustom(){const v=parseInt($('addnum').value,10);if(!(v>=1&&v<=255))return;$('addnum').value='';if(sel.some(x=>x.g===v))return;if(sel.length>=6){$('gmsg').textContent='Max 6 active groups.';return;}sel.push({g:v,m:15});renderActive();renderCatalog();}"
"async function applySelection(label){const m=$('gmsg');const j=await api('/api/groups',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({groups:sel.map(x=>x.g),masks:sel.map(x=>x.m)})});m.textContent=j.ok?(`Applied${label?' '+label:''}: ${j.groups.map(pad3).join(', ')} (saved to NVS)`):'Apply failed';}"
"async function toggleCarousel(){const j=await api('/api/carousel',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({enabled:!carOn})});carOn=!!j.enabled;updateCarBtn(0);}"
"function updateCarBtn(last){const b=$('carbtn');b.textContent=carOn?'Carousel: ON':'Carousel: OFF';b.className=carOn?'w':'';$('cinfo').textContent=carOn?`Slow Carousel (~3 Hz): 118, 004, 003, 020, 032, 106, 113${last?' • last: '+pad3(last):''}`:'Carousel OFF — 100% of bandwidth dedicated to core groups above.';}"
"function renderActive(){$('selcnt').textContent=`${sel.length}/6`;const hz=sel.length?Math.round((carOn?30:33)/sel.length):0;$('rate').textContent=hz?`~${hz} Hz/core`:'';"
"$('active').innerHTML=sel.map(it=>{const inf=info(it.g),vals=liveVals[it.g]||[0,0,0,0];"
"const blks=inf[3].map((lbl,bi)=>{const on=(it.m&(1<<bi))!==0;return `<div class='blk ${on?'on':''}' onclick='toggleBlock(${it.g},${bi})'><span>${on?'✓':'○'} ${lbl}</span><span class=bv>${vals[bi]!==undefined?vals[bi].toFixed(1):'--'}</span></div>`;}).join('');"
"return `<div class=selgrp><div class=selhead><span><b>${pad3(it.g)}</b>${inf[2]}</span><button class='sm d' onclick='toggleGroup(${it.g})'>×</button></div><div class=bgrid>${blks}</div></div>`;}).join('');}"
"function renderCats(){const cs=['All',...new Set(catalog.map(x=>x[1]))];$('cats').innerHTML=cs.map(c=>`<span class='pill ${catFilter===c?'on':''}' onclick='catFilter=\"${c}\";renderCats();renderCatalog()'>${c}</span>`).join('');}"
"function renderCatalog(){const q=($('q').value||'').toLowerCase().trim();"
"const rows=catalog.filter(x=>{if(catFilter!=='All'&&x[1]!==catFilter)return false;if(!q)return true;return pad3(x[0]).includes(q)||String(x[0])===q||x[1].toLowerCase().includes(q)||x[2].toLowerCase().includes(q)||x[3].some(b=>b.toLowerCase().includes(q));});"
"$('catcnt').textContent=`${rows.length}/${catalog.length}`;"
"$('catlist').innerHTML=rows.map(x=>{const on=sel.some(s=>s.g===x[0]);return `<div class='crow ${on?'sel':''}' onclick='toggleGroup(${x[0]})'><div><div class=ct><b>${pad3(x[0])}</b>${x[2]} <span class=sub>[${x[1]}]</span></div><div class=cb>${x[3].join(' • ')}</div></div><span class='badge ${on?'ok':''}'>${on?'ON':'+'}</span></div>`;}).join('');}"
/* DTCs */
"async function readDtc(){$('dmsg').textContent='Querying ECU...';await api('/api/dtc/read',{method:'POST'});}"
"async function saveDtc(){const j=await api('/api/dtc/save',{method:'POST'});$('dmsg').textContent=j.ok?'Snapshot saved to DTCS.CSV':'SD not mounted — kept in NVS.';}"
"async function clearDtc(){if(!confirm('Clear ALL 01-Engine fault codes? (Saved DTCS.CSV history is kept.)'))return;$('dmsg').textContent='Clearing...';await api('/api/dtc/clear',{method:'POST'});}"
"async function mark(){await api('/api/mark',{method:'POST'});}"
"function badges(st){let h='';if(st&0x80)h+='<span class=\"st mil\">MIL</span>';if(st&0x40)h+='<span class=\"st sta\">STATIC</span>';if(st&0x08)h+='<span class=\"st act\">CONF</span>';if(st&0x04)h+='<span class=st>PEND</span>';if(st&0x01)h+='<span class=st>FAIL</span>';if(!h&&st)h+='<span class=st>INT</span>';return h;}"
/* Canvas helpers */
"function prepCv(id,hCss){const c=$(id);if(!c)return null;const dpr=Math.min(window.devicePixelRatio||1,2);const w=c.clientWidth||320,h=hCss||c.clientHeight||140;if(c.width!==Math.round(w*dpr)||c.height!==Math.round(h*dpr)){c.width=Math.round(w*dpr);c.height=Math.round(h*dpr);}const x=c.getContext('2d');x.setTransform(dpr,0,0,dpr,0,0);x.clearRect(0,0,w,h);return {x,w,h};}"
"function drawGrid(x,w,h,ymin,ymax,ticks){x.strokeStyle='#1f2630';x.lineWidth=1;x.fillStyle='#6e7681';x.font='10px system-ui';for(let i=0;i<ticks.length;i++){const v=ticks[i];const y=h-10-((v-ymin)/(ymax-ymin))*(h-20);x.beginPath();x.moveTo(30,y);x.lineTo(w-6,y);x.stroke();x.fillText(String(v),3,y+3);}}"
"function drawSeries(x,w,h,key,ymin,ymax,col,lw){if(hist.length<2)return;x.strokeStyle=col;x.lineWidth=lw||2;x.beginPath();for(let i=0;i<hist.length;i++){const px=30+(i/(MAXH-1))*(w-36);const v=hist[i][key];const cl=Math.max(ymin,Math.min(ymax,v));const py=h-10-((cl-ymin)/(ymax-ymin))*(h-20);if(i===0)x.moveTo(px,py);else x.lineTo(px,py);}x.stroke();}"
"function drawGCircle(cv,sz,showTrail){const x=cv.getContext('2d'),cx=sz/2,cy=sz/2,r=sz*0.42;x.clearRect(0,0,sz,sz);x.strokeStyle='#242d38';x.lineWidth=1.5;"
"for(const f of [0.333,0.666,1]){x.beginPath();x.arc(cx,cy,r*f,0,Math.PI*2);x.stroke();}"
"x.beginPath();x.moveTo(cx-r,cy);x.lineTo(cx+r,cy);x.moveTo(cx,cy-r);x.lineTo(cx,cy+r);x.stroke();"
"if(showTrail&&hist.length>1){const st=Math.max(0,hist.length-20);for(let i=st+1;i<hist.length;i++){const a=(i-st)/(hist.length-st);x.strokeStyle=`rgba(57,197,207,${(a*0.8).toFixed(2)})`;x.lineWidth=2;x.beginPath();"
"x.moveTo(cx+Math.max(-1.5,Math.min(1.5,-hist[i-1].ay))/1.5*r,cy+Math.max(-1.5,Math.min(1.5,-hist[i-1].ax))/1.5*r);"
"x.lineTo(cx+Math.max(-1.5,Math.min(1.5,-hist[i].ay))/1.5*r,cy+Math.max(-1.5,Math.min(1.5,-hist[i].ax))/1.5*r);x.stroke();}}"
"if(lastS&&lastS.imu){const px=cx+Math.max(-1.5,Math.min(1.5,-lastS.imu.ay))/1.5*r,py=cy+Math.max(-1.5,Math.min(1.5,-lastS.imu.ax))/1.5*r;"
"x.fillStyle='#f0883e';x.beginPath();x.arc(px,py,sz>190?6:7,0,Math.PI*2);x.fill();x.strokeStyle='#fff';x.lineWidth=1.5;x.stroke();}"
"if(showTrail){x.fillStyle='#6e7681';x.font='11px system-ui';x.fillText('0.5g',cx+4,cy-r*0.333-2);x.fillText('1.0g',cx+4,cy-r*0.666-2);x.fillText('1.5g',cx+4,cy-r-2);}}"
"function drawCharts(){$('ch-cnt').textContent=hist.length+' pts';"
"let c=prepCv('cv-bst',150);if(c){drawGrid(c.x,c.w,c.h,-12,24,[-10,0,10,20]);drawSeries(c.x,c.w,c.h,'specPsi',-12,24,'#d29922',1.5);drawSeries(c.x,c.w,c.h,'bst',-12,24,'#f0883e',2.2);drawSeries(c.x,c.w,c.h,'rpm',0,7000,'#39c5cf',1.6);}"
"const gc=prepCv('cv-gcirc',240);if(gc){const sz=Math.min(gc.w,gc.h);gc.x.translate((gc.w-sz)/2,0);drawGCircle($('cv-gcirc'),sz,true);}"
"c=prepCv('cv-imu',130);if(c){drawGrid(c.x,c.w,c.h,-1.5,1.5,[-1,0,1]);drawSeries(c.x,c.w,c.h,'ax',-1.5,1.5,'#3fb950',1.8);drawSeries(c.x,c.w,c.h,'ay',-1.5,1.5,'#58a6ff',1.8);drawSeries(c.x,c.w,c.h,'azm',-1.5,1.5,'#8b949e',1.4);}"
"c=prepCv('cv-gyr',130);if(c){drawGrid(c.x,c.w,c.h,-100,100,[-100,-50,0,50,100]);drawSeries(c.x,c.w,c.h,'wx',-100,100,'#3fb950',1.8);drawSeries(c.x,c.w,c.h,'wy',-100,100,'#58a6ff',1.8);drawSeries(c.x,c.w,c.h,'wz',-100,100,'#f0883e',1.8);}"
"c=prepCv('cv-spd',135);if(c){const sm=metric?160:100;drawGrid(c.x,c.w,c.h,0,sm,metric?[0,40,80,120,160]:[0,25,50,75,100]);drawSeries(c.x,c.w,c.h,'thr',0,100,'#3fb950',1.6);drawSeries(c.x,c.w,c.h,'ped',0,100,'#f0883e',1.6);drawSeries(c.x,c.w,c.h,'spdU',0,sm,'#58a6ff',2.2);}"
"c=prepCv('cv-thm',130);if(c){drawGrid(c.x,c.w,c.h,-10,120,[0,30,60,90,120]);drawSeries(c.x,c.w,c.h,'clt',-10,120,'#f85149',2);drawSeries(c.x,c.w,c.h,'iat',-10,120,'#f0883e',1.8);drawSeries(c.x,c.w,c.h,'tim',-20,50,'#39c5cf',1.6);}"
"if(hist.length){const l=hist[hist.length-1];$('ch-bst-cur').textContent=`${l.bst>=0?'+':''}${l.bst.toFixed(1)} PSI • ${Math.round(l.rpm)} RPM`;$('ch-g-cur').textContent=`${l.gt.toFixed(2)} g`;}}"
"function drawMap(){const c=prepCv('cv-map',220);if(!c)return;const {x,w,h}=c;"
"if(trk.length<1){x.fillStyle='#6e7681';x.font='12px system-ui';x.textAlign='center';x.fillText('Waiting for GPS 2D/3D fix...',w/2,h/2);return;}"
"let mnx=0,mxx=0,mny=0,mxy=0;for(const p of trk){if(p.x<mnx)mnx=p.x;if(p.x>mxx)mxx=p.x;if(p.y<mny)mny=p.y;if(p.y>mxy)mxy=p.y;}"
"const span=Math.max(40,mxx-mnx,mxy-mny)*1.25;const cx=(mnx+mxx)/2,cy=(mny+mxy)/2;const sc=Math.min(w-24,h-24)/span;"
"const px=v=>w/2+(v-cx)*sc,py=v=>h/2-(v-cy)*sc;"
"x.strokeStyle='#1f2630';x.lineWidth=1;x.beginPath();x.moveTo(0,h/2);x.lineTo(w,h/2);x.moveTo(w/2,0);x.lineTo(w/2,h);x.stroke();"
"x.fillStyle='#6e7681';x.font='10px system-ui';x.fillText('N',w/2+4,12);x.fillText(Math.round(span)+' m box',8,h-8);"
"if(trk.length>1){x.strokeStyle='#39c5cf';x.lineWidth=2.5;x.lineJoin='round';x.beginPath();trk.forEach((p,i)=>{if(i===0)x.moveTo(px(p.x),py(p.y));else x.lineTo(px(p.x),py(p.y));});x.stroke();}"
"const lst=trk[trk.length-1];x.fillStyle='#f0883e';x.beginPath();x.arc(px(lst.x),py(lst.y),5.5,0,Math.PI*2);x.fill();x.strokeStyle='#fff';x.lineWidth=1.5;x.stroke();"
"$('g-trk-span').textContent=`Box ~${Math.round(span)}m • rel. E/N`;}"
/* Main render */
"function renderAll(s){lastS=s;"
"const c=$('conn');c.textContent=s.can_ok?(s.turbo?'TP20 TURBO':'TP20 OK'):'NO ECU';c.className='badge '+(s.can_ok?'ok':'er');"
"setHP('hp-can',s.can_st,'CAN '+(ST_NM[s.can_st]||'--'));"
"setHP('hp-imu',s.imu.st,'IMU '+(ST_NM[s.imu.st]||'--'));"
"setHP('hp-sd',s.sys.sd_st,'SD '+(ST_NM[s.sys.sd_st]||'--'));"
"setHP('hp-gps',s.gps.st,'GPS '+(s.gps.fix>=3?'3D':s.gps.fix===2?'2D':ST_NM[s.gps.st]||'--'));"
/* Peaks */
"const gt=Math.hypot(s.imu.ax,s.imu.ay);"
"if(s.rpm>pkRpm)pkRpm=s.rpm;if(s.boost>pkBst)pkBst=s.boost;if(gt>pkG)pkG=gt;"
/* Live tab */
"$('rpm').textContent=Math.round(s.rpm);$('pk-rpm').textContent='PK '+Math.round(pkRpm);"
"$('b-rpm').style.width=Math.max(0,Math.min(100,s.rpm/70))+'%';"
"$('bst').textContent=(s.boost>=0?'+':'')+s.boost.toFixed(1);$('pk-bst').textContent='PK '+(pkBst>-90?((pkBst>=0?'+':'')+pkBst.toFixed(1)):'--');"
"const bb=$('b-bst');bb.style.width=Math.max(0,Math.min(100,(s.boost+12)/36*100))+'%';bb.style.background=s.boost>18?'var(--er)':s.boost>2?'var(--ac)':'var(--cy)';"
"const spdK=s.can_ok&&s.spd>0?s.spd:(s.gps.fix>=2?s.gps.spd:s.spd);"
"$('spd').textContent=kph2u(spdK).toFixed(0);"
"$('maf').textContent=s.maf.toFixed(1);$('load').textContent=s.load.toFixed(0);$('iat').textContent=s.iat.toFixed(0);"
"$('clt').textContent=s.clt.toFixed(0);$('n75').textContent=s.n75.toFixed(0);$('spec').textContent=s.spec.toFixed(0);"
"$('tim').textContent=s.tim.toFixed(1);$('inj').textContent=s.inj.toFixed(2);$('ped').textContent=s.ped.toFixed(0);"
"$('thr').textContent=s.thr.toFixed(0);$('vlt').textContent=s.vlt.toFixed(1);"
"$('imu-hz-lbl').textContent=s.imu_hz+' Hz';"
"$('gx').textContent=(s.imu.ax>=0?'+':'')+s.imu.ax.toFixed(2);$('gy').textContent=(s.imu.ay>=0?'+':'')+s.imu.ay.toFixed(2);"
"$('gz').textContent=(s.imu.az>=0?'+':'')+s.imu.az.toFixed(2);$('gt').textContent=gt.toFixed(2);"
"$('wx').textContent=(s.imu.gx>=0?'+':'')+s.imu.gx.toFixed(1);$('wy').textContent=(s.imu.gy>=0?'+':'')+s.imu.gy.toFixed(1);"
"$('wz').textContent=(s.imu.gz>=0?'+':'')+s.imu.gz.toFixed(1);$('itmp').textContent=s.imu.temp?s.imu.temp.toFixed(1):'--';"
"$('gpk').textContent=pkG.toFixed(2)+' / '+s.imu.peak.toFixed(2);"
"drawGCircle($('cv-gmini'),184,false);"
"$('health').textContent=`SD: ${s.sd_kb}KB (${s.sd_file||'none'}) • CAN: ${s.can_hz}Hz E=${s.eflg} • GPS: ${s.gps.sats}s • DRP: ${s.drops} • MK: ${s.marks}`;"
/* GPS tab */
"const g=s.gps;"
"const gfx=$('g-fix');gfx.textContent=g.fix>=3?'3D FIX':g.fix===2?'2D FIX':g.rx>0?'NO FIX':'NO UART';"
"gfx.className='badge '+(g.fix>=3?'ok':g.fix===2?'wn':'er');"
"if(g.utc){const p=g.utc.split(' ');$('g-utc').textContent=p[1]||'--:--:--';$('g-date').textContent=(p[0]||'')+' UTC';"
"const lk=(g.utc_v&2)!==0;$('g-tlock').textContent=lk?'LOCK':'CLK';$('g-tlock').className='badge '+(lk?'ok':'bl');"
"try{const d=new Date(p[0]+'T'+p[1]+'Z');$('g-loc').textContent='Local '+d.toLocaleTimeString();}catch(e){}}"
"else{$('g-utc').textContent='--:--:--';$('g-date').textContent='Waiting for GPS time...';$('g-tlock').textContent='WAIT';$('g-tlock').className='badge';$('g-loc').textContent='';}"
"$('g-hacc').textContent=g.hacc.toFixed(1);$('g-alt').textContent=m2alt(g.alt).toFixed(0);"
"$('g-spd').textContent=kph2u(g.spd).toFixed(1);$('g-hdg').textContent=g.hdg.toFixed(0);"
"$('g-meta').textContent=`iTOW: ${g.itow} ms • ${g.hz} Hz • RX: ${g.rx} B/s • ${Math.round(g.baud/1000)}k baud`;"
"$('g-sat').textContent=`${g.used} used / ${g.total} seen`;"
"$('g-cg').textContent=g.g;$('g-ce').textContent=g.e;$('g-cc').textContent=g.c;$('g-cr').textContent=g.r;"
"$('g-bars').innerHTML=(g.top||[]).map(t=>{const pct=Math.max(0,Math.min(100,t.c/45*100));const bc=t.c>=28?'var(--ok)':t.c>=20?'var(--warn)':'var(--er)';"
"return `<div class=cno><b>${t.l||'---'}</b><div class=cb><i style='width:${pct.toFixed(1)}%;background:${bc}'></i><span class=thr></span></div><span style='text-align:right'>${t.c} dB</span></div>`;}).join('');"
"updLL(g);"
/* Track breadcrumb (relative meters only) */
"if(g.fix>=2&&(Math.abs(g.lat)>0.1||Math.abs(g.lon)>0.1)){"
"if(!trkOrig)trkOrig={lat:g.lat,lon:g.lon};"
"const mx=(g.lon-trkOrig.lon)*111320*Math.cos(trkOrig.lat*Math.PI/180),my=(g.lat-trkOrig.lat)*110574;"
"const lst=trk[trk.length-1];if(!lst||Math.hypot(mx-lst.x,my-lst.y)>1.5){trk.push({x:mx,y:my});if(trk.length>MAXTRK)trk.shift();$('g-trk-cnt').textContent=trk.length+' pts';}}"
"if(tab==='gps')drawMap();"
/* Charts buffer */
"if(!paused){const specPsi=Math.max(-12,Math.min(24,(s.spec-910)/68.9476));"
"hist.push({rpm:s.rpm,bst:s.boost,specPsi,ax:s.imu.ax,ay:s.imu.ay,azm:s.imu.az-1,wx:s.imu.gx,wy:s.imu.gy,wz:s.imu.gz,gt,spdU:kph2u(spdK),thr:s.thr,ped:s.ped,clt:s.clt,iat:s.iat,tim:s.tim});"
"if(hist.length>MAXH)hist.shift();if(tab==='charts')drawCharts();}"
/* Blocks & DTCs */
"for(const gv of (s.gvals||[])){liveVals[gv.g]=gv.v;}"
"carOn=!!s.carousel;updateCarBtn(s.carousel_last||0);"
"if(!initDone){sel=s.groups.map((g,i)=>({g:g,m:(s.masks&&s.masks[i])?s.masks[i]:15}));initDone=true;renderCatalog();}"
"renderActive();"
"if(s.dtc_busy){$('dmsg').textContent='ECU working...';}else if(s.dtc_msg){$('dmsg').textContent=s.dtc_msg;}"
"const meta=[];if(s.dtc_nvs)meta.push('restored from flash');if(s.dtc_ts)meta.push(`@ ${s.dtc_ts}s uptime`);if(s.dtc_saves)meta.push(`${s.dtc_saves} SD save(s)`);"
"$('dmeta').textContent=meta.join(' • ');"
"$('dtcs').innerHTML=(s.dtcs||[]).map(d=>`<div class=dtc><div class=dtc-top><span>${d.c}</span><span>${badges(d.s)}<span class=st>0x${d.s.toString(16).toUpperCase().padStart(2,'0')}</span></span></div><div class=dtc-desc>${d.d}</div></div>`).join('');"
/* Diag tab */
"$('dg-fw').textContent='FW '+s.sys.fw;"
"const rows=[['CAN / TWAI',s.can_st,s.can_det||''],['IMU (ISM330)',s.imu.st,s.imu.det||''],['MicroSD',s.sys.sd_st,s.sys.sd_det||''],['GPS (M10)',s.gps.st,s.gps.det||''],['OLED (SSD1351)',s.sys.disp_st,s.sys.disp_det||'']];"
"$('dg-sub').innerHTML=rows.map(r=>`<tr><td><b>${r[0]}</b></td><td><span class='badge ${ST_CL[r[1]]||''}'>${ST_NM[r[1]]||'--'}</span></td><td class=sub>${r[2]}</td></tr>`).join('');"
"$('dg-chz').textContent=s.can_hz;$('dg-eflg').textContent=s.eflg;$('dg-tec').textContent=s.tec;$('dg-rec').textContent=s.rec;"
"$('dg-sdf').textContent=s.sys.sd_free_mb;$('dg-sdk').textContent=s.sd_kb;$('dg-drp').textContent=s.drops;$('dg-cli').textContent=s.sys.ap_cli;"
"$('dg-ring-l').textContent=`Ring Buffer: ${s.sys.ring_used} / ${s.sys.ring_cap}`;$('dg-psram').textContent=s.sys.psram?'Octal PSRAM':'SRAM fallback';"
"$('dg-ring-b').style.width=(s.sys.ring_cap?Math.min(100,s.sys.ring_used/s.sys.ring_cap*100):0).toFixed(1)+'%';"
"$('dg-info').textContent=`File: ${s.sd_file||'none'} • Uptime: ${fmtUp(s.sys.up_s)} • Marks: ${s.marks}`;"
"$('dg-cluster').textContent=s.sys.cluster_ok?`Cluster (17 G002): ${s.sys.odo_km.toFixed(0)} km • ${s.sys.fuel_l.toFixed(1)} L (${s.sys.fuel_kg.toFixed(1)} kg) • ${s.sys.fuel_ohm.toFixed(0)} Ω`:'Cluster (17 G002): no reply (boot one-shot)';"
"$('dg-sync').textContent=`Sync IRQ: IMU ${s.sys.imu_irq?s.sys.imu_irq_hz+' Hz':'POLL'} • PPS ${s.sys.pps_cnt>0?('#'+s.sys.pps_cnt+(s.sys.pps_us?' ('+(s.sys.pps_us-1000000>=0?'+':'')+(s.sys.pps_us-1000000)+'us)':'')):'waiting'}`;"
"let raw=(s.gvals||[]).map(gv=>`<tr><td><b style='color:var(--ac)'>${pad3(gv.g)}</b></td>${gv.v.map(v=>`<td>${v.toFixed(2)}</td>`).join('')}</tr>`).join('');"
"if(s.car_g>0&&s.car_v)raw+=`<tr><td><span style='color:var(--cy)'>C${pad3(s.car_g)}</span></td>${s.car_v.map(v=>`<td>${v.toFixed(2)}</td>`).join('')}</tr>`;"
"$('dg-raw').innerHTML=raw||'<tr><td colspan=5 class=sub>No group data yet</td></tr>';"
"}"
"async function loadLogs(){const el=$('lg-list');el.textContent='Loading SD logs...';"
"try{const d=await api('/api/logs');if(!d.ok){$('lg-cnt').textContent='ERR';el.textContent=d.err||'SD not mounted';return;}"
"const fs=d.files||[];$('lg-cnt').textContent=fs.length+' file'+(fs.length===1?'':'s');"
"$('lg-free').textContent=(d.free_mb||0)+' MB free';"
"if(!fs.length){el.textContent='No log files found in /logs.';return;}"
"const fsz=b=>b>=1048576?(b/1048576).toFixed(2)+' MB':b>=1024?(b/1024).toFixed(1)+' KB':b+' B';"
"el.innerHTML='<table class=tbl><thead><tr><th>File</th><th>Size</th><th></th></tr></thead><tbody>'+"
"fs.map(f=>`<tr><td><b>${f.n}</b>${f.a?' <span class=\"badge ok\" style=\"margin-left:4px\">LIVE</span>':''}</td><td>${fsz(f.s)}</td><td style='text-align:right'><a class='btn sm p' href='/api/logs/dl?name=${encodeURIComponent(f.n)}' download='${f.n}'>Download</a></td></tr>`).join('')+'</tbody></table>';"
"}catch(e){$('lg-cnt').textContent='ERR';el.textContent='Failed to load log list.';}}"
"async function tick(){try{const s=await api('/api/status');renderAll(s);}catch(e){const c=$('conn');c.textContent='offline';c.className='badge er';}}"
"window.addEventListener('resize',()=>{if(tab==='charts')drawCharts();if(tab==='gps')drawMap();});"
"async function init(){updUnitLbl();renderBuiltins();renderPresets();try{catalog=await api('/api/catalog');for(const x of catalog)catMap[x[0]]=x;renderCats();renderCatalog();}catch(e){$('catlist').textContent='Catalog load failed';}await tick();setInterval(tick,500);}"
"init();"
"</script></body></html>";

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    (void)arg; (void)data;
    if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        app_state_lock();
        app_state_mut()->ap_clients++;
        app_state_unlock();
        ESP_LOGI(TAG, "Phone connected to AP");
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        app_state_lock();
        if (app_state_mut()->ap_clients > 0) app_state_mut()->ap_clients--;
        app_state_unlock();
        ESP_LOGI(TAG, "Phone disconnected from AP");
    }
}

static esp_err_t handle_index(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_catalog(httpd_req_t *req) {
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "max-age=3600");
    return httpd_resp_send(req, KWP_CATALOG_JSON, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_status(httpd_req_t *req) {
    telemetry_snapshot_t s;
    app_state_get(&s);

    uint64_t now_us = (uint64_t)esp_timer_get_time();
    uint32_t up_s = (s.boot_us > 0 && now_us >= s.boot_us) ? (uint32_t)((now_us - s.boot_us) / 1000000ULL)
                                                           : (uint32_t)(now_us / 1000000ULL);
    char utc_str[32] = "";
    if (s.gps_utc_year >= 2024) {
        snprintf(utc_str, sizeof(utc_str), "%04u-%02u-%02u %02u:%02u:%02u",
                 s.gps_utc_year, s.gps_utc_mon, s.gps_utc_day,
                 s.gps_utc_hr, s.gps_utc_min, s.gps_utc_sec);
    }

    char esc_can_det[64], esc_imu_det[64], esc_gps_det[64], esc_sd_det[64], esc_disp_det[64], esc_dtc_msg[112], esc_sd_file[56];
    append_json_str(esc_can_det, sizeof(esc_can_det), s.can.detail);
    append_json_str(esc_imu_det, sizeof(esc_imu_det), s.imu.detail);
    append_json_str(esc_gps_det, sizeof(esc_gps_det), s.gps.detail);
    append_json_str(esc_sd_det, sizeof(esc_sd_det), s.sd.detail);
    append_json_str(esc_disp_det, sizeof(esc_disp_det), s.disp.detail);
    append_json_str(esc_dtc_msg, sizeof(esc_dtc_msg), s.dtc_msg);
    append_json_str(esc_sd_file, sizeof(esc_sd_file), s.log_filename);

    static char resp[8192];
    int n = 0;
    n += snprintf(resp + n, sizeof(resp) - n,
        "{\"can_ok\":%s,\"turbo\":%s,\"carousel\":%s,\"carousel_last\":%u,"
        "\"can_st\":%d,\"can_det\":%s,\"can_hz\":%lu,\"eflg\":\"%02X\",\"tec\":%u,\"rec\":%u,"
        "\"rpm\":%.1f,\"spd\":%.1f,\"map\":%.1f,\"boost\":%.2f,\"spec\":%.0f,\"maf\":%.2f,"
        "\"load\":%.1f,\"inj\":%.2f,\"thr\":%.1f,\"ped\":%.1f,\"iat\":%.1f,\"tim\":%.1f,"
        "\"clt\":%.1f,\"vlt\":%.2f,\"n75\":%.1f,"
        "\"imu_hz\":%lu,\"sd_kb\":%lu,\"sd_file\":%s,\"drops\":%lu,\"marks\":%lu,"
        "\"car_g\":%u,\"car_v\":[%.2f,%.2f,%.2f,%.2f],"
        "\"imu\":{\"st\":%d,\"det\":%s,\"hz\":%lu,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"temp\":%.1f,\"peak\":%.3f},"
        "\"gps\":{\"st\":%d,\"det\":%s,\"fix\":%u,\"sats\":%u,\"used\":%u,\"total\":%u,\"hz\":%lu,"
        "\"hacc\":%.1f,\"alt\":%.1f,\"spd\":%.1f,\"hdg\":%.1f,\"lat\":%.7f,\"lon\":%.7f,"
        "\"itow\":%lu,\"utc\":\"%s\",\"utc_v\":%u,\"rx\":%lu,\"baud\":%lu,"
        "\"g\":%u,\"e\":%u,\"c\":%u,\"r\":%u,\"top\":[",
        (s.can.state == SUBSYS_OK) ? "true" : "false",
        s.tp20_turbo ? "true" : "false",
        s.carousel_enabled ? "true" : "false",
        s.carousel_last_grp,
        (int)s.can.state, esc_can_det, (unsigned long)s.can_hz, s.can_eflg, s.can_tec, s.can_rec,
        s.rpm, s.speed_kph, s.map_kpa, s.boost_psi, s.spec_boost_mbar, s.maf_gs,
        s.load_pct, s.inj_ms, s.thr_pct, s.pedal_pct, s.iat_c, s.timing_deg,
        s.coolant_c, s.ecu_v, s.n75_pct,
        (unsigned long)s.imu_hz, (unsigned long)(s.sd_bytes_written / 1024), esc_sd_file,
        (unsigned long)s.ring_drops, (unsigned long)s.mark_count,
        s.carousel_last_snap.group,
        s.carousel_last_snap.vals[0], s.carousel_last_snap.vals[1],
        s.carousel_last_snap.vals[2], s.carousel_last_snap.vals[3],
        (int)s.imu.state, esc_imu_det, (unsigned long)s.imu_hz, s.ax_g, s.ay_g, s.az_g,
        s.gx_dps, s.gy_dps, s.gz_dps, s.imu_temp_c, s.peak_g,
        (int)s.gps.state, esc_gps_det, s.gps_fix_type, s.gps_sats, s.gps_sat_used, s.gps_sat_total,
        (unsigned long)s.gps_hz,
        s.gps_hacc_m, s.gps_alt_m, s.gps_speed_kph, s.gps_heading_deg, s.gps_lat_deg, s.gps_lon_deg,
        (unsigned long)s.gps_itow_ms, utc_str, s.gps_utc_valid,
        (unsigned long)s.gps_rx_bps, (unsigned long)s.gps_baud,
        s.gps_sat_gps, s.gps_sat_gal, s.gps_sat_bds, s.gps_sat_glo);

    for (int k = 0; k < 4; k++) {
        char esc_lbl[24];
        append_json_str(esc_lbl, sizeof(esc_lbl), s.gps_top_lbl[k]);
        n += snprintf(resp + n, sizeof(resp) - n, "%s{\"l\":%s,\"c\":%u}",
                      k ? "," : "", esc_lbl, s.gps_top_cno[k]);
    }

    n += snprintf(resp + n, sizeof(resp) - n,
        "]},\"sys\":{\"up_s\":%lu,\"fw\":\"%s\",\"disp_st\":%d,\"disp_det\":%s,"
        "\"sd_st\":%d,\"sd_det\":%s,\"sd_free_mb\":%lu,\"ring_used\":%lu,\"ring_cap\":%lu,"
        "\"psram\":%s,\"ap_cli\":%u,"
        "\"cluster_ok\":%s,\"odo_km\":%.1f,\"fuel_l\":%.1f,\"fuel_ohm\":%.1f,\"fuel_kg\":%.2f,"
        "\"imu_irq\":%s,\"imu_irq_hz\":%lu,\"pps_cnt\":%lu,\"pps_us\":%lu},\"groups\":[",
        (unsigned long)up_s, LOGGER_FW_VERSION,
        (int)s.disp.state, esc_disp_det,
        (int)s.sd.state, esc_sd_det,
        (unsigned long)s.sd_free_mb, (unsigned long)s.ring_used, (unsigned long)s.ring_cap,
        s.psram_active ? "true" : "false", s.ap_clients,
        s.cluster_valid ? "true" : "false", s.odo_km, s.fuel_liters, s.fuel_ohm, s.fuel_mass_kg,
        s.imu_int_active ? "true" : "false", (unsigned long)s.imu_int_hz,
        (unsigned long)s.gps_pps_count, (unsigned long)s.gps_pps_period_us);

    for (uint8_t i = 0; i < s.log_group_count && i < APP_MAX_GROUPS; i++) {
        n += snprintf(resp + n, sizeof(resp) - n, "%s%u", i ? "," : "", s.log_groups[i]);
    }

    n += snprintf(resp + n, sizeof(resp) - n, "],\"masks\":[");
    for (uint8_t i = 0; i < s.log_group_count && i < APP_MAX_GROUPS; i++) {
        uint8_t m = s.log_bmasks[i] ? s.log_bmasks[i] : 0x0F;
        n += snprintf(resp + n, sizeof(resp) - n, "%s%u", i ? "," : "", m);
    }

    n += snprintf(resp + n, sizeof(resp) - n, "],\"gvals\":[");
    for (uint8_t i = 0; i < s.log_group_count && i < APP_MAX_GROUPS; i++) {
        const app_group_snap_t *gs = &s.group_snaps[i];
        n += snprintf(resp + n, sizeof(resp) - n, "%s{\"g\":%u,\"v\":[%.2f,%.2f,%.2f,%.2f]}",
                      i ? "," : "", s.log_groups[i],
                      gs->vals[0], gs->vals[1], gs->vals[2], gs->vals[3]);
    }

    n += snprintf(resp + n, sizeof(resp) - n,
        "],\"dtc_busy\":%s,\"dtc_nvs\":%s,\"dtc_ts\":%lu,\"dtc_saves\":%lu,\"dtc_msg\":%s,\"dtcs\":[",
        s.dtc_busy ? "true" : "false",
        s.dtc_from_nvs ? "true" : "false",
        (unsigned long)s.dtc_read_uptime_s,
        (unsigned long)s.dtc_sd_saves,
        esc_dtc_msg);

    for (uint8_t i = 0; i < s.dtc_count && i < APP_MAX_DTCS && n < (int)sizeof(resp) - 220; i++) {
        char code_str[8];
        kwp_format_dtc(s.dtcs[i].code, code_str);
        char esc_desc[160];
        append_json_str(esc_desc, sizeof(esc_desc), dtc_describe(s.dtcs[i].code));
        n += snprintf(resp + n, sizeof(resp) - n, "%s{\"c\":\"%s\",\"s\":%u,\"d\":%s}",
                      i ? "," : "", code_str, s.dtcs[i].status, esc_desc);
    }

    n += snprintf(resp + n, sizeof(resp) - n, "]}");
    if (n >= (int)sizeof(resp)) n = (int)sizeof(resp) - 1;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, resp, n);
}

static uint8_t parse_u8_array(const char *start, uint8_t *out, uint8_t max_out, long lo, long hi, bool dedup) {
    uint8_t count = 0;
    const char *p = start;
    while (*p && *p != ']' && count < max_out) {
        if (isdigit((unsigned char)*p)) {
            char *end = NULL;
            long v = strtol(p, &end, 10);
            if (v >= lo && v <= hi) {
                bool dup = false;
                if (dedup) {
                    for (uint8_t j = 0; j < count; j++) {
                        if (out[j] == (uint8_t)v) { dup = true; break; }
                    }
                }
                if (!dup) out[count++] = (uint8_t)v;
            }
            p = end ? end : (p + 1);
        } else {
            p++;
        }
    }
    return count;
}

static esp_err_t handle_groups_post(httpd_req_t *req) {
    char body[256] = { 0 };
    int len = req->content_len;
    if (len <= 0 || len >= (int)sizeof(body)) {
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":false}");
    }
    int r = httpd_req_recv(req, body, len);
    if (r <= 0) {
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"ok\":false}");
    }
    body[r] = '\0';

    uint8_t parsed[APP_MAX_GROUPS] = { 0 };
    uint8_t masks[APP_MAX_GROUPS] = { 0x0F, 0x0F, 0x0F, 0x0F, 0x0F, 0x0F };
    const char *gp = strstr(body, "\"groups\"");
    gp = gp ? strchr(gp, '[') : strchr(body, '[');
    uint8_t count = parse_u8_array(gp ? gp : body, parsed, APP_MAX_GROUPS, 1, 255, true);

    const char *mp = strstr(body, "\"masks\"");
    if (mp) {
        mp = strchr(mp, '[');
        if (mp) {
            uint8_t mcount = parse_u8_array(mp, masks, APP_MAX_GROUPS, 1, 15, false);
            for (uint8_t i = mcount; i < count; i++) masks[i] = 0x0F;
        }
    }

    bool ok = (count > 0) && app_groups_set_masked(parsed, masks, count, true);
    char out[192];
    int n = snprintf(out, sizeof(out), "{\"ok\":%s,\"groups\":[", ok ? "true" : "false");
    for (uint8_t i = 0; i < count; i++) {
        n += snprintf(out + n, sizeof(out) - n, "%s%u", i ? "," : "", parsed[i]);
    }
    n += snprintf(out + n, sizeof(out) - n, "],\"masks\":[");
    for (uint8_t i = 0; i < count; i++) {
        n += snprintf(out + n, sizeof(out) - n, "%s%u", i ? "," : "", masks[i]);
    }
    snprintf(out + n, sizeof(out) - n, "]}");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, out);
}

static esp_err_t handle_dtc_read(httpd_req_t *req) {
    app_dtc_request(DTC_REQ_READ);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"queued\":true}");
}

static esp_err_t handle_dtc_clear(httpd_req_t *req) {
    app_dtc_request(DTC_REQ_CLEAR);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"queued\":true}");
}

static esp_err_t handle_dtc_save(httpd_req_t *req) {
    bool ok = app_dtc_save_to_sd();
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, ok ? "{\"ok\":true}" : "{\"ok\":false}");
}

static esp_err_t handle_dtc_csv(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"DTCS.CSV\"");

    telemetry_snapshot_t snap;
    app_state_get(&snap);
    if (snap.sd.state == SUBSYS_OK) {
        app_sd_set_wants_bus(true);
        app_tp20_txn_lock();
        app_spi3_lock();
        FILE *f = fopen(SD_MOUNT_POINT "/logs/DTCS.CSV", "r");
        app_spi3_unlock();
        if (f) {
            char chunk[512];
            while (1) {
                app_spi3_lock();
                size_t got = fread(chunk, 1, sizeof(chunk), f);
                app_spi3_unlock();
                if (got == 0) break;
                if (httpd_resp_send_chunk(req, chunk, (ssize_t)got) != ESP_OK) break;
            }
            app_spi3_lock();
            fclose(f);
            app_spi3_unlock();
            app_tp20_txn_unlock();
            app_sd_set_wants_bus(false);
            return httpd_resp_send_chunk(req, NULL, 0);
        }
        app_tp20_txn_unlock();
        app_sd_set_wants_bus(false);
    }

    static char csv[4096];
    int n = snprintf(csv, sizeof(csv), "scan_id,log_file,uptime_s,code,status_hex,flags,description\n");
    for (uint8_t i = 0; i < snap.dtc_count && i < APP_MAX_DTCS && n < (int)sizeof(csv) - 160; i++) {
        char code_str[8], flags[32];
        kwp_format_dtc(snap.dtcs[i].code, code_str);
        dtc_status_flags(snap.dtcs[i].status, flags, sizeof(flags));
        n += snprintf(csv + n, sizeof(csv) - n, "%lu,%s,%lu,%s,0x%02X,\"%s\",\"%s\"\n",
                      (unsigned long)snap.dtc_read_seq, snap.log_filename, (unsigned long)snap.dtc_read_uptime_s,
                      code_str, snap.dtcs[i].status, flags, dtc_describe(snap.dtcs[i].code));
    }
    return httpd_resp_send(req, csv, n);
}

typedef struct {
    char     name[32];
    uint32_t size;
    bool     active;
} log_file_entry_t;

static bool is_safe_log_filename(const char *name) {
    if (!name || !name[0]) return false;
    size_t len = strlen(name);
    if (len > 31 || name[0] == '.' || strstr(name, "..") != NULL) return false;
    for (size_t i = 0; i < len; i++) {
        unsigned char c = (unsigned char)name[i];
        if (!(isalnum(c) || c == '.' || c == '_' || c == '-')) return false;
    }
    return true;
}

static int cmp_log_entry_desc(const void *a, const void *b) {
    const log_file_entry_t *ea = (const log_file_entry_t *)a;
    const log_file_entry_t *eb = (const log_file_entry_t *)b;
    /* Keep active file at the very top, then sort descending by filename */
    if (ea->active != eb->active) return ea->active ? -1 : 1;
    return strcmp(eb->name, ea->name);
}

static esp_err_t handle_logs_list(httpd_req_t *req) {
    telemetry_snapshot_t snap;
    app_state_get(&snap);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    if (snap.sd.state != SUBSYS_OK) {
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"SD not mounted\",\"files\":[]}");
    }

    static log_file_entry_t entries[64];
    int count = 0;

    app_sd_set_wants_bus(true);
    app_tp20_txn_lock();
    app_spi3_lock();
    DIR *dir = opendir(SD_MOUNT_POINT "/logs");
    if (dir) {
        struct dirent *ent;
        while ((ent = readdir(dir)) != NULL && count < 64) {
            if (!is_safe_log_filename(ent->d_name)) continue;
            char full[64];
            int flen = snprintf(full, sizeof(full), SD_MOUNT_POINT "/logs/%.31s", ent->d_name);
            if (flen <= 0 || flen >= (int)sizeof(full)) continue;
            struct stat st;
            if (stat(full, &st) != 0 || !S_ISREG(st.st_mode)) continue;
            snprintf(entries[count].name, sizeof(entries[count].name), "%.31s", ent->d_name);
            entries[count].size = (uint32_t)st.st_size;
            entries[count].active = (snap.log_filename[0] != '\0' &&
                                     strcasecmp(ent->d_name, snap.log_filename) == 0);
            count++;
        }
        closedir(dir);
    }
    app_spi3_unlock();
    app_tp20_txn_unlock();
    app_sd_set_wants_bus(false);

    if (!dir) {
        return httpd_resp_sendstr(req, "{\"ok\":false,\"err\":\"Cannot open /logs\",\"files\":[]}");
    }

    if (count > 1) {
        qsort(entries, (size_t)count, sizeof(entries[0]), cmp_log_entry_desc);
    }

    static char resp[4096];
    int n = snprintf(resp, sizeof(resp), "{\"ok\":true,\"free_mb\":%lu,\"files\":[",
                     (unsigned long)snap.sd_free_mb);
    for (int i = 0; i < count && n < (int)sizeof(resp) - 96; i++) {
        char esc_name[48];
        append_json_str(esc_name, sizeof(esc_name), entries[i].name);
        n += snprintf(resp + n, sizeof(resp) - n, "%s{\"n\":%s,\"s\":%lu,\"a\":%s}",
                      i ? "," : "", esc_name, (unsigned long)entries[i].size,
                      entries[i].active ? "true" : "false");
    }
    n += snprintf(resp + n, sizeof(resp) - n, "]}");
    return httpd_resp_send(req, resp, n);
}

static esp_err_t handle_logs_dl(httpd_req_t *req) {
    char query[96] = { 0 };
    char name[40] = { 0 };
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "name", name, sizeof(name)) != ESP_OK ||
        !is_safe_log_filename(name)) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "Invalid log filename");
    }

    telemetry_snapshot_t snap;
    app_state_get(&snap);
    if (snap.sd.state != SUBSYS_OK) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "SD card not mounted");
    }

    char path[96];
    snprintf(path, sizeof(path), SD_MOUNT_POINT "/logs/%s", name);

    app_sd_set_wants_bus(true);
    app_tp20_txn_lock();
    app_spi3_lock();
    FILE *f = fopen(path, "r");
    app_spi3_unlock();
    app_tp20_txn_unlock();
    app_sd_set_wants_bus(false);

    if (!f) {
        httpd_resp_set_status(req, "404 Not Found");
        return httpd_resp_sendstr(req, "Log file not found");
    }

    char disp[96];
    snprintf(disp, sizeof(disp), "attachment; filename=\"%s\"", name);
    size_t nlen = strlen(name);
    bool is_csv = (nlen >= 4 && strcasecmp(name + nlen - 4, ".csv") == 0);
    httpd_resp_set_type(req, is_csv ? "text/csv; charset=utf-8" : "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition", disp);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    static char dl_buf[4096];
    esp_err_t send_err = ESP_OK;
    while (1) {
        app_sd_set_wants_bus(true);
        app_tp20_txn_lock();
        app_spi3_lock();
        size_t got = fread(dl_buf, 1, sizeof(dl_buf), f);
        app_spi3_unlock();
        app_tp20_txn_unlock();
        app_sd_set_wants_bus(false);

        if (got == 0) break;
        send_err = httpd_resp_send_chunk(req, dl_buf, (ssize_t)got);
        if (send_err != ESP_OK) break;
        /* Brief yield so CAN / SD tasks never starve during big Wi-Fi transfers */
        vTaskDelay(1);
    }

    app_sd_set_wants_bus(true);
    app_tp20_txn_lock();
    app_spi3_lock();
    fclose(f);
    app_spi3_unlock();
    app_tp20_txn_unlock();
    app_sd_set_wants_bus(false);

    if (send_err != ESP_OK) return send_err;
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t handle_carousel_post(httpd_req_t *req) {
    char body[64] = { 0 };
    int len = req->content_len;
    if (len > 0 && len < (int)sizeof(body)) {
        int r = httpd_req_recv(req, body, len);
        if (r > 0) body[r] = '\0';
    }
    bool en = (strstr(body, "false") == NULL && strstr(body, ":0") == NULL);
    app_carousel_set(en, true);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, en ? "{\"enabled\":true}" : "{\"enabled\":false}");
}

static esp_err_t handle_mark(httpd_req_t *req) {
    app_trigger_sync_mark();
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

esp_err_t web_ui_start(void) {
#if !WIFI_AP_ENABLED
    return ESP_OK;
#else
    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t ev_err = esp_event_loop_create_default();
    if (ev_err != ESP_OK && ev_err != ESP_ERR_INVALID_STATE) {
        return ev_err;
    }
    s_ap_netif = esp_netif_create_default_wifi_ap();
    if (s_ap_netif) {
        esp_netif_set_hostname(s_ap_netif, "gli");
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_init failed (%s) — AP disabled", esp_err_to_name(err));
        return err;
    }

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));

    wifi_config_t ap_cfg = {
        .ap = {
            .ssid = WIFI_AP_SSID,
            .ssid_len = strlen(WIFI_AP_SSID),
            .password = WIFI_AP_PASS,
            .channel = WIFI_AP_CHANNEL,
            .max_connection = WIFI_AP_MAX_CONN,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    if (strlen(WIFI_AP_PASS) < 8) {
        ap_cfg.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_start failed (%s) — AP disabled", esp_err_to_name(err));
        return err;
    }

    if (!s_dns_task) {
        xTaskCreatePinnedToCore(dns_server_task, "dns_srv", 4096, NULL, 2, &s_dns_task, 0);
    }

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    hcfg.core_id = 0;
    hcfg.stack_size = 8192;
    hcfg.max_uri_handlers = 16;

    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &hcfg) != ESP_OK) {
        ESP_LOGW(TAG, "httpd_start failed");
        return ESP_FAIL;
    }

    static const httpd_uri_t uris[] = {
        { .uri = "/",              .method = HTTP_GET,  .handler = handle_index },
        { .uri = "/api/catalog",   .method = HTTP_GET,  .handler = handle_catalog },
        { .uri = "/api/status",    .method = HTTP_GET,  .handler = handle_status },
        { .uri = "/api/logs",      .method = HTTP_GET,  .handler = handle_logs_list },
        { .uri = "/api/logs/dl",   .method = HTTP_GET,  .handler = handle_logs_dl },
        { .uri = "/api/groups",    .method = HTTP_POST, .handler = handle_groups_post },
        { .uri = "/api/carousel",  .method = HTTP_POST, .handler = handle_carousel_post },
        { .uri = "/api/dtc/read",  .method = HTTP_POST, .handler = handle_dtc_read },
        { .uri = "/api/dtc/clear", .method = HTTP_POST, .handler = handle_dtc_clear },
        { .uri = "/api/dtc/save",  .method = HTTP_POST, .handler = handle_dtc_save },
        { .uri = "/api/dtc/csv",   .method = HTTP_GET,  .handler = handle_dtc_csv },
        { .uri = "/api/mark",      .method = HTTP_POST, .handler = handle_mark },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(srv, &uris[i]);
    }

    app_state_lock();
    app_state_mut()->ap_active = true;
    app_state_unlock();

    ESP_LOGI(TAG, "Wi-Fi AP '%s' (pass: '%s') online -> http://gli.log (or http://192.168.4.1)", WIFI_AP_SSID, WIFI_AP_PASS);
    return ESP_OK;
#endif
}
