// sentai_httpd.cc — HTTP file browser, static allocations only.
//
// GET /api/ls  and  GET /api/raw  are handled by the dedicated lfs_task
// (priority 2) — tcpip_thread never blocks waiting for LFS.  The browser
// retries on {"error":"lfs_busy"} (already implemented in browser.html).
//
// POST /api/write, /api/mkdir, /api/rm run in tcpip_thread.  They call
// lfs_* directly; the internal g_lfs_user_mutex serialises per-call access.
// Worst-case stall (~700ms on lfs_file_close) is within USB NCM tolerance.

#include <cstdio>
#include <cstring>

#include "browser_html_data.h"
#include "libs/base/filesystem.h"
#include "libs/base/fx_user_fs.h"
#include "libs/base/http_server.h"
#include "sentai_fs_task.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/freertos_kernel/include/semphr.h"

extern "C" int  sentai_usb_drive_get(void);
extern "C" void sentai_http_activity(void);

namespace {

// ─── Static SDRAM buffers ─────────────────────────────────────────────────

static constexpr size_t kBrowserHtmlCacheMax = 64 * 1024;
static uint8_t g_browser_html_cache_buf[kBrowserHtmlCacheMax]
    __attribute__((section(".sdram_bss")));
static size_t g_browser_html_cache_len = 0;

// POST upload body (512 KB max)
// 2026-10-31: 512 KB -> 1 MB (EdgeTPU model uploads over HTTP now that the
// NCM path runs at ~5 MB/s).  Bodies above the cap are drained and answered
// with an explicit JSON error instead of lwIP's generic 404 page.
static constexpr size_t kPostBufSize = 1024 * 1024;
static void* g_post_conn = nullptr;     // active POST connection (FS-C5)
static bool  g_post_too_large = false;
static int   g_post_content_len = 0;
static uint8_t g_post_buf[kPostBufSize]
    __attribute__((section(".sdram_noinit"))); /* EXP-s279: scratch, not zeroed at boot */
static size_t g_post_buf_len = 0;
static char   g_post_uri[256] = {};

// POST result
static char g_post_result[256] = "{\"ok\":false}";

// Active reader count on mutable g_browser_html_cache_buf (tcpip_thread only).
static int g_browser_cache_readers = 0;

// ─── pextension sentinels for FsReadCustom (FS-C6) ───────────────────────
// Returning file->data = nullptr + file->index = 0 forces lwIP httpd to stream
// through hs->buf (HTTP_IS_DYNAMIC_FILE(hs) == 1 -> TCP_WRITE_FLAG_COPY),
// eliminating zero-copy UAF on mutable shared buffers after FsCloseCustom().
static const uint8_t g_resp_tag         = 0;  // lfs_task g_resp_buf
static const uint8_t g_post_result_tag  = 1;  // mutable g_post_result
static const uint8_t g_browser_cache_tag = 2; // mutable g_browser_html_cache_buf

// ─── Path validation ──────────────────────────────────────────────────────

static bool ValidPath(const char* p) {
  return p && p[0] == '/' && !strstr(p, "..");
}

// ─── Deploy/cache browser.html at startup ────────────────────────────────

static void LoadBrowserHtmlCache() {
  g_browser_html_cache_len = 0;
  FxStat st;
  if (FxUserStat("/.sys/browser.html", &st) && st.exists && !st.is_dir &&
      st.size > 0 && st.size <= kBrowserHtmlCacheMax) {
    size_t n = FxUserReadFile("/.sys/browser.html",
                              g_browser_html_cache_buf, st.size);
    if (n == st.size) {
      g_browser_html_cache_len = n;
      printf("[httpd] browser.html cached from user FS (%u bytes)\r\n",
             (unsigned)n);
      return;
    }
  }
  FxUserMakeDir("/.sys");
  if (FxUserWriteFile("/.sys/browser.html",
                      reinterpret_cast<const uint8_t*>(browser_html_data),
                      browser_html_data_len)) {
    printf("[httpd] Deployed embedded browser.html (%u bytes)\r\n",
           (unsigned)browser_html_data_len);
  }
}

// ─── HTTP server ──────────────────────────────────────────────────────────

// Immutable .rodata responses — safe for lwIP zero-copy with file->index = file->len.
static const char kLfsBusy[]    = "{\"error\":\"lfs_busy\"}";
static const char kTooLarge[]   = "{\"error\":\"too_large\",\"max\":1048576}";
static const char kPostBusy[]   = "{\"ok\":false,\"error\":\"post_busy\"}";
static const char kPostBadUri[] = "{\"ok\":false,\"error\":\"invalid_uri\"}";

class SentaiHttpServer : public coralmicro::HttpServer {
 public:
  int FsOpenCustom(struct fs_file* file, const char* name) override {
    std::memset(file, 0, sizeof(*file));

    // ── Static browser UI (never rate-limited) ──────────────────────────
    if (strcmp(name, "/") == 0 || strcmp(name, "/index.html") == 0 ||
        strcmp(name, "/index.shtml") == 0 ||
        strcmp(name, "/browser.html") == 0) {
      sentai_http_activity();
      if (g_browser_html_cache_len > 0) {
        // Mutable SDRAM cache: stream via FsReadCustom so lwIP uses TCP_WRITE_FLAG_COPY (FS-C6).
        file->data       = nullptr;
        file->len        = static_cast<int>(g_browser_html_cache_len);
        file->index      = 0;
        file->flags      = FS_FILE_FLAGS_HEADER_PERSISTENT;
        file->pextension = const_cast<uint8_t*>(&g_browser_cache_tag);
        g_browser_cache_readers++;
      } else {
        // Immutable embedded .rodata: zero-copy is safe.
        file->data  = reinterpret_cast<const char*>(browser_html_data);
        file->len   = static_cast<int>(browser_html_data_len);
        file->index = file->len;
        file->flags = FS_FILE_FLAGS_HEADER_PERSISTENT;
      }
      return 1;
    }

    // ── POST result (mutable static string -> stream via FsReadCustom, FS-C6)
    if (strcmp(name, "/api/_pr") == 0) {
      sentai_http_activity();
      file->data       = nullptr;
      file->len        = static_cast<int>(strlen(g_post_result));
      file->index      = 0;
      file->flags      = FS_FILE_FLAGS_HEADER_PERSISTENT;
      file->pextension = const_cast<uint8_t*>(&g_post_result_tag);
      return 1;
    }

    // ── Rejected POST immutable replies (FS-C5) ─────────────────────────
    if (strcmp(name, "/api/_post_busy") == 0) {
      sentai_http_activity();
      file->data  = kPostBusy;
      file->len   = static_cast<int>(sizeof(kPostBusy) - 1);
      file->index = file->len;
      file->flags = FS_FILE_FLAGS_HEADER_PERSISTENT;
      return 1;
    }
    if (strcmp(name, "/api/_post_bad_uri") == 0) {
      sentai_http_activity();
      file->data  = kPostBadUri;
      file->len   = static_cast<int>(sizeof(kPostBadUri) - 1);
      file->index = file->len;
      file->flags = FS_FILE_FLAGS_HEADER_PERSISTENT;
      return 1;
    }

    // ── All other API endpoints ──────────────────────────────────────────
    if (strncmp(name, "/api/", 5) != 0) return 0;

    sentai_http_activity();

    // ── GET /api/ls and /api/raw — served via lfs_task (non-blocking) ──
    if (strncmp(name, "/api/ls", 7) == 0 || strncmp(name, "/api/raw", 8) == 0) {
      sentai_fs_req_type_t req_type;
      const char* path;

      if (strncmp(name, "/api/ls", 7) == 0) {
        req_type = FS_REQ_LS;
        path = name + 7;
        // lwIP's httpd rewrites trailing-slash URIs by appending one of its
        // default index filenames (index.shtml/ssi/shtm/html/htm), so a GET
        // for "/api/ls/" arrives here as "/api/ls/index.shtml".  Strip that
        // artefact so the caller's intent (list the parent dir) is honoured.
        static char ls_path_buf[256];
        size_t plen = strlen(path);
        static const char* const kIndexSuffixes[] = {
            "/index.shtml", "/index.ssi", "/index.shtm",
            "/index.html", "/index.htm"};
        for (size_t i = 0; i < sizeof(kIndexSuffixes)/sizeof(kIndexSuffixes[0]); ++i) {
          size_t slen = strlen(kIndexSuffixes[i]);
          if (plen >= slen && strcmp(path + plen - slen, kIndexSuffixes[i]) == 0) {
            size_t keep = plen - slen;
            if (keep >= sizeof(ls_path_buf)) keep = sizeof(ls_path_buf) - 1;
            memcpy(ls_path_buf, path, keep);
            ls_path_buf[keep] = '\0';
            path = ls_path_buf;
            break;
          }
        }
        if (*path == '\0' || strcmp(path, "/") == 0) path = "/";
        else if (!ValidPath(path)) path = "/";
      } else {
        req_type = FS_REQ_RAW;
        path = name + 8;
        if (!ValidPath(path)) {
          return 0;  // 404
        }
      }

      size_t len = sentai_fs_try_serve(req_type, path);
      if (len == (size_t)-1) {
        return 0;  // 404: file not found or empty
      }
      if (len == FS_RESP_TOO_LARGE) {
        // Explicit refusal: immutable .rodata reply (safe for zero-copy).
        file->data  = kTooLarge;
        file->len   = static_cast<int>(sizeof(kTooLarge) - 1);
        file->index = file->len;
        file->flags = FS_FILE_FLAGS_HEADER_PERSISTENT;
        return 1;
      }
      if (len == 0) {
        // Not ready — tell browser to retry.
        file->data  = kLfsBusy;
        file->len   = static_cast<int>(sizeof(kLfsBusy) - 1);
        file->index = file->len;
        file->flags = FS_FILE_FLAGS_HEADER_PERSISTENT;
        return 1;
      }

      // Data ready — stream from lfs_task SDRAM buffer via FsReadCustom so
      // lwIP sets HTTP_IS_DYNAMIC_FILE(hs) -> TCP_WRITE_FLAG_COPY (FS-C6).
      // SLOT_IDLE is released in FsCloseCustom only after all bytes are copied.
      file->data       = nullptr;
      file->len        = static_cast<int>(len);
      file->index      = 0;
      file->flags      = FS_FILE_FLAGS_HEADER_PERSISTENT;
      file->pextension = const_cast<uint8_t*>(&g_resp_tag);
      return 1;
    }

    return 0;  // unknown API endpoint → 404
  }

  int FsReadCustom(struct fs_file* file, char* buffer, int count) override {
    if (!file || !buffer || count <= 0) return FS_READ_EOF;
    const uint8_t* src = nullptr;
    int max_len = file->len;
    if (file->pextension == &g_resp_tag) {
      src = sentai_fs_resp_buf();
      int cap = static_cast<int>(sentai_fs_resp_cap());
      if (max_len > cap) max_len = cap;
    } else if (file->pextension == &g_post_result_tag) {
      src = reinterpret_cast<const uint8_t*>(g_post_result);
      int cap = static_cast<int>(sizeof(g_post_result) - 1);
      if (max_len > cap) max_len = cap;
    } else if (file->pextension == &g_browser_cache_tag) {
      src = g_browser_html_cache_buf;
      int cap = static_cast<int>(g_browser_html_cache_len);
      if (max_len > cap) max_len = cap;
    } else {
      return FS_READ_EOF;
    }
    int remaining = max_len - file->index;
    if (remaining <= 0) return FS_READ_EOF;
    if (count > remaining) count = remaining;
    std::memcpy(buffer, src + file->index, static_cast<size_t>(count));
    file->index += count;
    return count;
  }

  void FsCloseCustom(struct fs_file* file) override {
    if (file->pextension == &g_resp_tag) {
      sentai_fs_resp_done();
    } else if (file->pextension == &g_browser_cache_tag) {
      if (g_browser_cache_readers > 0) g_browser_cache_readers--;
    }
    // No heap to free — all buffers are static.
  }

  // ── POST ────────────────────────────────────────────────────────────────

  err_t PostBegin(void* connection, const char* uri,
                  const char* http_request, u16_t http_request_len,
                  int content_len, char* response_uri,
                  u16_t response_uri_len, u8_t* post_auto_wnd) override {
    (void)http_request; (void)http_request_len;
    // Reject concurrent POSTs cleanly without clobbering g_post_buf/uri (FS-C5).
    if (g_post_conn != nullptr) {
      snprintf(response_uri, response_uri_len, "/api/_post_busy");
      return ERR_USE;
    }
    // Reject negative Content-Length or URI truncation (FS-C5).
    if (content_len < 0 || uri == nullptr || strlen(uri) >= sizeof(g_post_uri)) {
      snprintf(response_uri, response_uri_len, "/api/_post_bad_uri");
      return ERR_ARG;
    }
    // Accept the connection even when the body is too big: drain it and
    // answer with a JSON error in PostFinished (ERR_MEM here made lwIP emit
    // its HTML 404 page, which curl users read as "endpoint missing").
    g_post_conn        = connection;
    g_post_too_large   = content_len > static_cast<int>(kPostBufSize);
    g_post_content_len = content_len;
    snprintf(g_post_uri, sizeof(g_post_uri), "%s", uri);
    g_post_buf_len = 0;
    *post_auto_wnd = 1;
    return ERR_OK;
  }

  err_t PostReceiveData(void* connection, struct pbuf* p) override {
    if (connection != g_post_conn) {
      pbuf_free(p);
      return ERR_VAL;
    }
    if (g_post_too_large) { pbuf_free(p); return ERR_OK; }   // drain only
    for (struct pbuf* q = p; q; q = q->next) {
      size_t avail = kPostBufSize - g_post_buf_len;
      size_t copy  = (q->len < avail) ? q->len : avail;
      memcpy(g_post_buf + g_post_buf_len, q->payload, copy);
      g_post_buf_len += copy;
    }
    pbuf_free(p);
    return ERR_OK;
  }

  void PostFinished(void* connection, char* response_uri,
                    u16_t response_uri_len) override {
    // Ignore stale/foreign connections so they never corrupt an active POST (FS-C5).
    if (connection != g_post_conn) {
      snprintf(response_uri, response_uri_len, "/api/_post_busy");
      return;
    }
    g_post_conn = nullptr;

    snprintf(g_post_result, sizeof(g_post_result),
             "{\"ok\":false,\"error\":\"unknown endpoint\"}");

    if (g_post_too_large) {
      snprintf(g_post_result, sizeof(g_post_result),
               "{\"ok\":false,\"error\":\"too_large\",\"size\":%d,\"max\":%u}",
               g_post_content_len, (unsigned)kPostBufSize);
    } else if (g_post_buf_len != static_cast<size_t>(g_post_content_len)) {
      // Aborted TCP connection: NEVER overwrite SD files with truncated data (FS-C5).
      snprintf(g_post_result, sizeof(g_post_result),
               "{\"ok\":false,\"error\":\"aborted\",\"got\":%u,\"expected\":%d}",
               (unsigned)g_post_buf_len, g_post_content_len);
    } else if (sentai_usb_drive_get()) {
      snprintf(g_post_result, sizeof(g_post_result),
               "{\"ok\":false,\"error\":\"USB drive active — call "
               "sentai.usb.drive(0) first\"}");
    } else if (strncmp(g_post_uri, "/api/write/", 11) == 0) {
      DoWrite(g_post_uri + 10);
    } else if (strncmp(g_post_uri, "/api/mkdir/", 11) == 0) {
      DoMkdir(g_post_uri + 10);
    } else if (strncmp(g_post_uri, "/api/rm/", 8) == 0) {
      DoRemove(g_post_uri + 7);
    }

    snprintf(response_uri, response_uri_len, "/api/_pr");
  }

 private:
  // POST handlers run in tcpip_thread. They call lfs_* directly without
  // holding s_lfs_mutex — the internal g_lfs_user_mutex serialises each call.
  // Worst-case stall: ~700ms on lfs_file_close (flash GC); acceptable for
  // user-initiated writes (infrequent, within USB NCM watchdog tolerance).

  void DoWrite(const char* path) {
    if (!ValidPath(path)) {
      snprintf(g_post_result, sizeof(g_post_result),
               "{\"ok\":false,\"error\":\"invalid path\"}");
      return;
    }
    /* FxUserWriteFile creates leading directories internally. */
    int ok = FxUserWriteFile(path,
                             reinterpret_cast<const uint8_t*>(g_post_buf),
                             g_post_buf_len);
    if (ok) {
      if (strcmp(path, "/.sys/browser.html") == 0 &&
          g_post_buf_len <= kBrowserHtmlCacheMax &&
          g_browser_cache_readers == 0) {
        memcpy(g_browser_html_cache_buf, g_post_buf, g_post_buf_len);
        g_browser_html_cache_len = g_post_buf_len;
        printf("[httpd] browser.html cache refreshed (%u bytes)\r\n",
               (unsigned)g_post_buf_len);
      }
      snprintf(g_post_result, sizeof(g_post_result),
               "{\"ok\":true,\"size\":%lu}", (unsigned long)g_post_buf_len);
    } else {
      snprintf(g_post_result, sizeof(g_post_result),
               "{\"ok\":false,\"error\":\"write failed\"}");
    }
  }

  void DoMkdir(const char* path) {
    if (!ValidPath(path)) {
      snprintf(g_post_result, sizeof(g_post_result),
               "{\"ok\":false,\"error\":\"invalid path\"}");
      return;
    }
    int ok = FxUserMakeDirs(path);
    if (ok) {
      snprintf(g_post_result, sizeof(g_post_result), "{\"ok\":true}");
    } else {
      snprintf(g_post_result, sizeof(g_post_result),
               "{\"ok\":false,\"error\":\"mkdir failed\"}");
    }
  }

  void DoRemove(const char* path) {
    if (!ValidPath(path)) {
      snprintf(g_post_result, sizeof(g_post_result),
               "{\"ok\":false,\"error\":\"invalid path\"}");
      return;
    }
    int rc = FxUserRemove(path);
    if (rc == 0) {
      snprintf(g_post_result, sizeof(g_post_result), "{\"ok\":true}");
    } else {
      snprintf(g_post_result, sizeof(g_post_result),
               "{\"ok\":false,\"error\":\"remove failed (%d), "
               "directory not empty?\"}", rc);
    }
  }
};

}  // namespace

static bool g_httpd_started = false;

extern "C" int sentai_httpd_is_started(void) {
  return g_httpd_started ? 1 : 0;
}

extern "C" void sentai_httpd_start(void) {
  if (g_httpd_started) return;
  g_httpd_started = true;

  // LFS task must be started before we can serve GET requests.
  sentai_fs_task_start();

  LoadBrowserHtmlCache();

  static SentaiHttpServer server;
  coralmicro::UseHttpServer(&server);
  printf("[httpd] File browser at http://10.0.0.1/\r\n");
}
