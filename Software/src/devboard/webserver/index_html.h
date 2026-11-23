#ifndef INDEX_HTML_H
#define INDEX_HTML_H

// The icon itself is served from /favicon.svg (webserver.cpp) with a long
// cache lifetime, so every page carries only this link tag. Small-flash
// devices omit the icon entirely.
#ifndef SMALL_FLASH_DEVICE
#define INDEX_HTML_FAVICON_LINK "<link rel=\"icon\" href=\"/favicon.svg\">"
#else
#define INDEX_HTML_FAVICON_LINK ""
#endif  // SMALL_FLASH_DEVICE

#define INDEX_HTML_HEADER                                                                                                           \
  R"rawliteral(<!doctype html><html><head><meta charset="utf-8"><title>Battery Emulator</title>)rawliteral" INDEX_HTML_FAVICON_LINK \
  R"rawliteral(<meta name="viewport" content="width=device-width,initial-scale=1"><style>html{font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,Helvetica,Arial,sans-serif;background:#121316;color:#f3f5f8;text-align:center;-webkit-font-smoothing:antialiased}body{max-width:760px;margin:0 auto;padding:12px 14px 28px;box-sizing:border-box;font-variant-numeric:tabular-nums}h2{font-size:1.5rem;font-weight:700;letter-spacing:-.02em}</style><body>)rawliteral"
#define INDEX_HTML_FOOTER R"rawliteral(</body></html>)rawliteral";

// Help buttons (help.js). A page carries only this tag; the loader is cached by the browser and
// the texts are fetched from web_data/help/help.json, so neither costs flash per page.
#define HELP_SCRIPT "<script src=/help.js async></script>"

// Shared navigation row and buttons for subpages (/nav.css).
#define INDEX_HTML_NAV_CSS                                                                                     \
  "button,.battery-tab{background:#212327;color:#f3f5f8;border:1px solid #32363f;border-radius:10px;"          \
  "cursor:pointer;font-weight:500;transition:background .15s,border-color .15s}"                               \
  "button:hover,.battery-tab:hover{background:#2a2d34;border-color:#454b58}"                                   \
  ".subnav{display:flex;flex-wrap:wrap;justify-content:center;gap:8px;margin:0;padding:8px 0 18px}"            \
  ".subnav button{box-sizing:border-box;height:38px;margin:0;padding:0 18px;"                                  \
  "font:500 13.5px/1 -apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif}"
#define INDEX_HTML_NAV_LINK "<link rel=stylesheet href=/nav.css>"
#define INDEX_HTML_NAV_START "<div class=subnav><button onclick=\"location.href='/'\">Back to main page</button>"
#define INDEX_HTML_NAV_END "</div>"

// Shared chrome for the battery sub pages (More Battery Info, Cellmonitor).
#define INDEX_HTML_SUBPAGE_STYLE \
  INDEX_HTML_NAV_LINK R"rawliteral(<style>body{background:#121316;color:#f3f5f8}
button,.battery-tab{padding:10px 18px;margin:4px;display:inline-block;text-decoration:none;font:inherit}
.battery-tab[aria-current=page]{background:rgba(34,197,94,.16);color:#4ade80;border:1px solid #22c55e}
.battery-panel{background:#212327;border:1px solid #2e3138;padding:16px;margin-bottom:12px;border-radius:16px}
)rawliteral"

#define COMMON_JAVASCRIPT \
  R"rawliteral(
<script>
function askReboot() {
  if (window.confirm('Are you sure you want to reboot the emulator? NOTE: If emulator is handling contactors, they will open during reboot!')) {
    reboot();
  }
}
function reboot() {
  var xhr = new XMLHttpRequest();
  xhr.open('GET', '/reboot', true);
  xhr.send();
  setTimeout(function() {
    window.location = "/";
  }, 3000);
}
</script>
)rawliteral"

extern const char index_html[];
extern const char index_html_header[];
extern const char index_html_footer[];

#endif  // INDEX_HTML_H