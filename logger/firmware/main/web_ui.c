#include "web_ui.h"
#include "app_state.h"
#include "board_config.h"
#include "dtc_lookup.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "kwp_catalog.h"
#include "tp20_kwp.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "web_ui";

/* Self-contained offline mobile UI: telemetry, searchable MED9.1 group/block browser,
 * localStorage presets with JSON export/import, and detailed KWP2000 DTC viewer/export. */
static const char INDEX_HTML[] =
"<!doctype html><html lang=en><head><meta charset=utf-8>"
"<meta name=viewport content='width=device-width,initial-scale=1,maximum-scale=1'>"
"<title>Mk5 GLI Logger</title>"
"<style>"
":root{--bg:#0d1117;--card:#161b22;--bd:#30363d;--tx:#e6edf3;--mu:#8b949e;--ac:#f0883e;--ok:#3fb950;--er:#f85149;--bl:#58a6ff}"
"*{box-sizing:border-box}body{margin:0 auto;padding:10px;font-family:system-ui,-apple-system,sans-serif;background:var(--bg);color:var(--tx);max-width:600px}"
"h1{font-size:18px;margin:2px 0 8px;display:flex;justify-content:space-between;align-items:center}"
".badge{font-size:11px;padding:2px 8px;border-radius:99px;background:#21262d;border:1px solid var(--bd);color:var(--mu)}"
".badge.ok{color:var(--ok);border-color:var(--ok)}.badge.er{color:var(--er);border-color:var(--er)}"
".card{background:var(--card);border:1px solid var(--bd);border-radius:10px;padding:11px;margin-bottom:10px}"
".card h2{font-size:12px;text-transform:uppercase;letter-spacing:.06em;color:var(--mu);margin:0 0 8px;display:flex;justify-content:space-between;align-items:center}"
".grid{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}"
".kpi{background:#0d1117;border:1px solid var(--bd);border-radius:8px;padding:7px;text-align:center}"
".kpi .v{font-size:17px;font-weight:700;font-variant-numeric:tabular-nums}.kpi .l{font-size:10px;color:var(--mu);margin-top:2px}"
"input[type=text],input[type=number]{width:100%;padding:8px 10px;border-radius:8px;border:1px solid var(--bd);background:#0d1117;color:var(--tx);font-size:14px}"
"button,a.btn,label.btn{border:1px solid var(--bd);background:#21262d;color:var(--tx);padding:7px 10px;border-radius:8px;font-size:12px;font-weight:600;cursor:pointer;text-decoration:none;display:inline-flex;align-items:center;gap:4px}"
"button.p{background:#1f6feb;border-color:#388bfd}button.d{background:#8e1e23;border-color:var(--er)}"
"button.w{background:#9e6a03;border-color:var(--ac)}button.sm{padding:4px 8px;font-size:11px}"
".row{display:flex;gap:6px;flex-wrap:wrap;margin-top:7px;align-items:center}"
".pills{display:flex;gap:5px;overflow-x:auto;padding:6px 0 4px;-webkit-overflow-scrolling:touch}"
".pill{white-space:nowrap;font-size:11px;padding:4px 9px;border-radius:99px;border:1px solid var(--bd);background:#0d1117;color:var(--mu);cursor:pointer}"
".pill.on{background:#1f6feb;border-color:#388bfd;color:#fff}"
".selgrp{border:1px solid var(--bd);border-radius:8px;padding:8px;margin-top:6px;background:#0d1117}"
".selhead{display:flex;justify-content:space-between;align-items:center;font-size:13px;font-weight:700;margin-bottom:6px}"
".selhead b{color:var(--ac);font-family:monospace;margin-right:6px}"
".bgrid{display:grid;grid-template-columns:repeat(2,1fr);gap:5px}"
".blk{border:1px solid var(--bd);border-radius:6px;padding:5px 7px;font-size:11px;display:flex;justify-content:space-between;align-items:center;cursor:pointer;background:#161b22;color:var(--mu);font-variant-numeric:tabular-nums}"
".blk.on{border-color:var(--ok);color:var(--tx);background:#122117}"
".blk .bv{font-weight:700;margin-left:6px;color:var(--bl)}"
".catlist{max-height:290px;overflow-y:auto;margin-top:6px;border:1px solid var(--bd);border-radius:8px;background:#0d1117}"
".crow{display:flex;justify-content:space-between;align-items:center;padding:7px 9px;border-bottom:1px solid #21262d;cursor:pointer}"
".crow:last-child{border-bottom:0}.crow.sel{background:#13233a}"
".crow .ct{font-size:13px;font-weight:600}.crow .ct b{color:var(--ac);font-family:monospace;margin-right:6px}"
".crow .cb{font-size:11px;color:var(--mu);margin-top:2px}"
".pitem{display:flex;justify-content:space-between;align-items:center;padding:6px 8px;border:1px solid var(--bd);border-radius:8px;margin-top:5px;background:#0d1117;font-size:12px}"
".dtc{padding:8px 10px;border:1px solid var(--bd);border-radius:8px;margin-top:6px;background:#0d1117}"
".dtc-top{display:flex;justify-content:space-between;align-items:center;font-family:monospace;font-size:14px;font-weight:700}"
".dtc-desc{font-size:12px;color:#c9d1d9;margin-top:3px;line-height:1.3}"
".st{font-size:10px;padding:2px 6px;border-radius:4px;background:#21262d;margin-left:4px;font-family:sans-serif;font-weight:600}"
".st.mil{background:#8e1e23;color:#fff}.st.act{background:#9e6a03;color:#fff}.st.sta{background:#1f6feb;color:#fff}"
".msg{font-size:12px;color:var(--mu);margin-top:6px;min-height:15px}"
".sub{font-size:11px;color:var(--mu);margin-top:5px}"
"</style></head><body>"
"<h1><span>Mk5 GLI Logger</span><span id=conn class=badge>connecting</span></h1>"

"<div class=card><h2>Live Telemetry <span id=rate style='color:var(--bl)'></span></h2><div class=grid>"
"<div class=kpi><div class=v id=rpm>--</div><div class=l>RPM</div></div>"
"<div class=kpi><div class=v id=bst>--</div><div class=l>BOOST PSI</div></div>"
"<div class=kpi><div class=v id=maf>--</div><div class=l>MAF g/s</div></div>"
"<div class=kpi><div class=v id=iat>--</div><div class=l>IAT C</div></div>"
"<div class=kpi><div class=v id=n75>--</div><div class=l>N75 %</div></div>"
"<div class=kpi><div class=v id=imu>--</div><div class=l>IMU HZ</div></div>"
"</div><div class=sub id=health>SD: -- | CAN: -- | DRP: --</div>"
"<div class=row><button class=w onclick=mark()>Sync Mark</button></div></div>"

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

"<div class=card><h2>Fault Codes (01-Engine KWP)</h2>"
"<div class=row>"
"<button class=p onclick=readDtc()>Read &amp; Save</button>"
"<button onclick=saveDtc()>Save to SD</button>"
"<a class=btn href='/api/dtc/csv' download='DTCS.CSV'>Export CSV</a>"
"<button class=d onclick=clearDtc()>Clear</button>"
"</div><div class=msg id=dmsg>Tap Read &amp; Save to query ECU.</div><div class=sub id=dmeta></div><div id=dtcs></div></div>"

"<script>"
"const PKEY='mk5_gli_presets_v1';"
"const BUILTINS=["
"{name:'Core (Default)',groups:[2,54,115],masks:[15,15,15]},"
"{name:'Boost',groups:[2,115,118],masks:[15,15,15]},"
"{name:'Timing/Knock',groups:[3,20,22,23],masks:[15,15,15,15]},"
"{name:'Fuel/HPFP',groups:[2,103,106,230],masks:[15,15,15,15]},"
"{name:'Lambda/O2',groups:[1,31,32,33],masks:[15,15,15,15]},"
"{name:'Idle/Throttle',groups:[50,54,60,62],masks:[15,15,15,15]},"
"{name:'Cooling',groups:[4,112,130,134],masks:[15,15,15,15]},"
"{name:'Misfire/Cam',groups:[14,15,16,93],masks:[15,15,15,15]},"
"{name:'Boost+Baro',groups:[2,113,115,118],masks:[15,15,15,15]}"
"];"
"let catalog=[],catMap={},catFilter='All',sel=[],liveVals={},initDone=false,carOn=true;"
"async function api(p,opt){const r=await fetch(p,opt);return r.json();}"
"function pad3(n){return String(n).padStart(3,'0');}"
"function info(g){return catMap[g]||[g,'Custom','Group '+pad3(g),['Blk 1','Blk 2','Blk 3','Blk 4']];}"
"function getPresets(){try{return JSON.parse(localStorage.getItem(PKEY)||'[]');}catch(e){return [];}}"
"function setPresets(arr){localStorage.setItem(PKEY,JSON.stringify(arr));renderPresets();}"
"function renderBuiltins(){document.getElementById('builtins').innerHTML=BUILTINS.map((p,i)=>`<button class=sm onclick='loadPresetObj(BUILTINS[${i}],true)'>${p.name}</button>`).join('');}"
"function renderPresets(){"
"const arr=getPresets();const el=document.getElementById('plist');"
"if(!arr.length){el.innerHTML='<div class=sub>No saved browser presets yet.</div>';return;}"
"el.innerHTML=arr.map((p,i)=>`<div class=pitem><span><b>${p.name}</b> <span class=sub>[${p.groups.map(pad3).join(', ')}]</span></span><span><button class='sm p' onclick='loadSaved(${i})'>Load</button> <button class='sm d' onclick='delPreset(${i})'>Del</button></span></div>`).join('');}"
"function loadSaved(i){const a=getPresets();if(a[i])loadPresetObj(a[i],true);}"
"function loadPresetObj(p,doApply){sel=p.groups.slice(0,6).map((g,i)=>({g:Number(g),m:(p.masks&&p.masks[i])?Number(p.masks[i])&15:15})).filter(x=>x.g>=1&&x.g<=255);renderActive();renderCatalog();if(doApply)applySelection(p.name);}"
"function savePreset(){const nm=document.getElementById('pname').value.trim();const m=document.getElementById('pmsg');"
"if(!nm){m.textContent='Enter a preset name first.';return;}if(!sel.length){m.textContent='Select at least 1 group.';return;}"
"const arr=getPresets().filter(x=>x.name!==nm);"
"arr.unshift({name:nm,groups:sel.map(x=>x.g),masks:sel.map(x=>x.m)});"
"setPresets(arr);document.getElementById('pname').value='';m.textContent='Saved preset \"'+nm+'\" in browser.';}"
"function delPreset(i){const a=getPresets();a.splice(i,1);setPresets(a);}"
"function exportPresets(){const payload={app:'gli_logger',v:1,current:{groups:sel.map(x=>x.g),masks:sel.map(x=>x.m)},presets:getPresets()};"
"const b=new Blob([JSON.stringify(payload,null,2)],{type:'application/json'});"
"const a=document.createElement('a');a.href=URL.createObjectURL(b);a.download='gli-logger-presets.json';a.click();"
"document.getElementById('pmsg').textContent='Exported gli-logger-presets.json';}"
"function importPresets(inp){const f=inp.files[0];if(!f)return;const r=new FileReader();"
"r.onload=()=>{try{const d=JSON.parse(r.result);const m=document.getElementById('pmsg');"
"let inc=Array.isArray(d)?d:(Array.isArray(d.presets)?d.presets:[]);"
"let cur=getPresets();let added=0;"
"for(const p of inc){if(p&&p.name&&Array.isArray(p.groups)&&p.groups.length){cur=cur.filter(x=>x.name!==p.name);cur.push({name:String(p.name),groups:p.groups.slice(0,6).map(Number),masks:(p.masks||[]).slice(0,6).map(Number)});added++;}}"
"setPresets(cur);"
"if(d.current&&Array.isArray(d.current.groups)&&d.current.groups.length){loadPresetObj(d.current,false);}"
"m.textContent=`Imported ${added} preset(s).`;}catch(e){document.getElementById('pmsg').textContent='Invalid JSON file.';}};r.readAsText(f);inp.value='';}"
"function toggleGroup(g){const idx=sel.findIndex(x=>x.g===g);"
"if(idx>=0){if(sel.length<=1){document.getElementById('gmsg').textContent='Keep at least 1 group selected.';return;}sel.splice(idx,1);}"
"else{if(sel.length>=6){document.getElementById('gmsg').textContent='Max 6 active groups (select fewer for higher Hz).';return;}sel.push({g:g,m:15});}"
"renderActive();renderCatalog();}"
"function toggleBlock(g,b){const it=sel.find(x=>x.g===g);if(!it)return;const nm=it.m^(1<<b);"
"if(nm===0){document.getElementById('gmsg').textContent='Keep at least 1 block enabled per group.';return;}it.m=nm;renderActive();}"
"function addCustom(){const v=parseInt(document.getElementById('addnum').value,10);if(!(v>=1&&v<=255))return;document.getElementById('addnum').value='';"
"if(sel.some(x=>x.g===v))return;if(sel.length>=6){document.getElementById('gmsg').textContent='Max 6 active groups.';return;}sel.push({g:v,m:15});renderActive();renderCatalog();}"
"async function applySelection(label){const m=document.getElementById('gmsg');"
"const j=await api('/api/groups',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({groups:sel.map(x=>x.g),masks:sel.map(x=>x.m)})});"
"m.textContent=j.ok?(`Applied${label?' '+label:''}: ${j.groups.map(pad3).join(', ')} (saved to NVS)`):'Apply failed';}"
"async function toggleCarousel(){const j=await api('/api/carousel',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({enabled:!carOn})});"
"carOn=!!j.enabled;updateCarBtn(0);}"
"function updateCarBtn(last){const b=document.getElementById('carbtn');b.textContent=carOn?'Carousel: ON':'Carousel: OFF';b.className=carOn?'w':'';"
"document.getElementById('cinfo').textContent=carOn?`Slow Carousel (~3 Hz): 118, 004, 003, 020, 032, 106, 113${last?' • last: '+pad3(last):''}`:'Carousel OFF — 100% of 33 Hz dedicated to core groups above.';}"
"function renderActive(){document.getElementById('selcnt').textContent=`${sel.length}/6`;"
"const hz=sel.length?Math.round((carOn?30:33)/sel.length):0;document.getElementById('rate').textContent=hz?`~${hz} Hz/core`:'';"
"document.getElementById('active').innerHTML=sel.map(it=>{const inf=info(it.g);const vals=liveVals[it.g]||[0,0,0,0];"
"const blks=inf[3].map((lbl,bi)=>{const on=(it.m&(1<<bi))!==0;return `<div class='blk ${on?'on':''}' onclick='toggleBlock(${it.g},${bi})'><span>${on?'✓':'○'} ${lbl}</span><span class=bv>${vals[bi]!==undefined?vals[bi].toFixed(1):'--'}</span></div>`;}).join('');"
"return `<div class=selgrp><div class=selhead><span><b>${pad3(it.g)}</b>${inf[2]}</span><button class='sm d' onclick='toggleGroup(${it.g})'>×</button></div><div class=bgrid>${blks}</div></div>`;}).join('');}"
"function renderCats(){const cs=['All',...new Set(catalog.map(x=>x[1]))];"
"document.getElementById('cats').innerHTML=cs.map(c=>`<span class='pill ${catFilter===c?'on':''}' onclick='catFilter=\"${c}\";renderCats();renderCatalog()'>${c}</span>`).join('');}"
"function renderCatalog(){const q=(document.getElementById('q').value||'').toLowerCase().trim();"
"const rows=catalog.filter(x=>{if(catFilter!=='All'&&x[1]!==catFilter)return false;if(!q)return true;"
"return pad3(x[0]).includes(q)||String(x[0])===q||x[1].toLowerCase().includes(q)||x[2].toLowerCase().includes(q)||x[3].some(b=>b.toLowerCase().includes(q));});"
"document.getElementById('catcnt').textContent=`${rows.length}/${catalog.length}`;"
"document.getElementById('catlist').innerHTML=rows.map(x=>{const on=sel.some(s=>s.g===x[0]);"
"return `<div class='crow ${on?'sel':''}' onclick='toggleGroup(${x[0]})'><div><div class=ct><b>${pad3(x[0])}</b>${x[2]} <span class=sub>[${x[1]}]</span></div><div class=cb>${x[3].join(' • ')}</div></div><span class='badge ${on?'ok':''}'>${on?'ON':'+'}</span></div>`;}).join('');}"
"async function readDtc(){document.getElementById('dmsg').textContent='Querying ECU...';await api('/api/dtc/read',{method:'POST'});}"
"async function saveDtc(){const j=await api('/api/dtc/save',{method:'POST'});document.getElementById('dmsg').textContent=j.ok?'Snapshot saved to DTCS.CSV':'SD not mounted — kept in NVS.';}"
"async function clearDtc(){if(!confirm('Clear ALL 01-Engine fault codes? (Saved DTCS.CSV history is kept.)'))return;document.getElementById('dmsg').textContent='Clearing...';await api('/api/dtc/clear',{method:'POST'});}"
"async function mark(){await api('/api/mark',{method:'POST'});}"
"function badges(st){let h='';if(st&0x80)h+='<span class=\"st mil\">MIL</span>';if(st&0x40)h+='<span class=\"st sta\">STATIC</span>';if(st&0x08)h+='<span class=\"st act\">CONF</span>';if(st&0x04)h+='<span class=st>PEND</span>';if(st&0x01)h+='<span class=st>FAIL</span>';if(!h&&st)h+='<span class=st>INT</span>';return h;}"
"async function tick(){try{const s=await api('/api/status');"
"const c=document.getElementById('conn');c.textContent=s.can_ok?(s.turbo?'TP20 TURBO':'TP20 OK'):'NO ECU';c.className='badge '+(s.can_ok?'ok':'er');"
"document.getElementById('rpm').textContent=Math.round(s.rpm);"
"document.getElementById('bst').textContent=(s.boost>=0?'+':'')+s.boost.toFixed(1);"
"document.getElementById('maf').textContent=s.maf.toFixed(1);"
"document.getElementById('iat').textContent=s.iat.toFixed(0);"
"document.getElementById('n75').textContent=s.n75.toFixed(0);"
"document.getElementById('imu').textContent=s.imu_hz;"
"document.getElementById('health').textContent=`SD: ${s.sd_kb}KB (${s.sd_file||'none'}) | CAN: ${s.can_hz}Hz E=${s.eflg} | DRP: ${s.drops} | MK: ${s.marks}`;"
"for(const gv of (s.gvals||[])){liveVals[gv.g]=gv.v;}"
"carOn=!!s.carousel;updateCarBtn(s.carousel_last||0);"
"if(!initDone){sel=s.groups.map((g,i)=>({g:g,m:(s.masks&&s.masks[i])?s.masks[i]:15}));initDone=true;renderCatalog();}"
"renderActive();"
"if(s.dtc_busy){document.getElementById('dmsg').textContent='ECU working...';}"
"else if(s.dtc_msg){document.getElementById('dmsg').textContent=s.dtc_msg;}"
"const meta=[];if(s.dtc_nvs)meta.push('restored from flash');if(s.dtc_ts)meta.push(`@ ${s.dtc_ts}s uptime`);if(s.dtc_saves)meta.push(`${s.dtc_saves} SD save(s)`);"
"document.getElementById('dmeta').textContent=meta.join(' • ');"
"document.getElementById('dtcs').innerHTML=(s.dtcs||[]).map(d=>`<div class=dtc><div class=dtc-top><span>${d.c}</span><span>${badges(d.s)}<span class=st>0x${d.s.toString(16).toUpperCase().padStart(2,'0')}</span></span></div><div class=dtc-desc>${d.d}</div></div>`).join('');"
"}catch(e){const c=document.getElementById('conn');c.textContent='offline';c.className='badge er';}}"
"async function init(){renderBuiltins();renderPresets();try{catalog=await api('/api/catalog');for(const x of catalog)catMap[x[0]]=x;renderCats();renderCatalog();}catch(e){document.getElementById('catlist').textContent='Catalog load failed';}await tick();setInterval(tick,500);}"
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
    httpd_resp_set_type(req, "text/html");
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

    static char resp[6144];
    int n = 0;
    n += snprintf(resp + n, sizeof(resp) - n,
        "{\"can_ok\":%s,\"turbo\":%s,\"carousel\":%s,\"carousel_last\":%u,\"rpm\":%.1f,\"boost\":%.2f,\"maf\":%.2f,"
        "\"iat\":%.1f,\"n75\":%.1f,\"load\":%.1f,\"inj\":%.2f,\"spec\":%.0f,"
        "\"imu_hz\":%lu,\"can_hz\":%lu,\"eflg\":\"%02X\",\"sd_kb\":%lu,"
        "\"sd_file\":\"%s\",\"drops\":%lu,\"marks\":%lu,\"groups\":[",
        (s.can.state == SUBSYS_OK) ? "true" : "false",
        s.tp20_turbo ? "true" : "false",
        s.carousel_enabled ? "true" : "false",
        s.carousel_last_grp,
        s.rpm, s.boost_psi, s.maf_gs, s.iat_c, s.n75_pct, s.load_pct, s.inj_ms, s.spec_boost_mbar,
        (unsigned long)s.imu_hz, (unsigned long)s.can_hz, s.can_eflg,
        (unsigned long)(s.sd_bytes_written / 1024), s.log_filename,
        (unsigned long)s.ring_drops, (unsigned long)s.mark_count);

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
        "],\"dtc_busy\":%s,\"dtc_nvs\":%s,\"dtc_ts\":%lu,\"dtc_saves\":%lu,\"dtc_msg\":\"%s\",\"dtcs\":[",
        s.dtc_busy ? "true" : "false",
        s.dtc_from_nvs ? "true" : "false",
        (unsigned long)s.dtc_read_uptime_s,
        (unsigned long)s.dtc_sd_saves,
        s.dtc_msg);

    for (uint8_t i = 0; i < s.dtc_count && i < APP_MAX_DTCS && n < (int)sizeof(resp) - 160; i++) {
        char code_str[8];
        kwp_format_dtc(s.dtcs[i].code, code_str);
        n += snprintf(resp + n, sizeof(resp) - n, "%s{\"c\":\"%s\",\"s\":%u,\"d\":\"%s\"}",
                      i ? "," : "", code_str, s.dtcs[i].status, dtc_describe(s.dtcs[i].code));
    }

    n += snprintf(resp + n, sizeof(resp) - n, "]}");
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
    esp_netif_create_default_wifi_ap();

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

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    hcfg.core_id = 0;
    hcfg.stack_size = 6144;
    hcfg.max_uri_handlers = 12;

    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &hcfg) != ESP_OK) {
        ESP_LOGW(TAG, "httpd_start failed");
        return ESP_FAIL;
    }

    static const httpd_uri_t uris[] = {
        { .uri = "/",              .method = HTTP_GET,  .handler = handle_index },
        { .uri = "/api/catalog",   .method = HTTP_GET,  .handler = handle_catalog },
        { .uri = "/api/status",    .method = HTTP_GET,  .handler = handle_status },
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

    ESP_LOGI(TAG, "Wi-Fi AP '%s' (pass: '%s') online -> http://192.168.4.1", WIFI_AP_SSID, WIFI_AP_PASS);
    return ESP_OK;
#endif
}
