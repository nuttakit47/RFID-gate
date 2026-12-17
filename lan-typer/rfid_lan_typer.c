// RFID LAN Typer - types the codes from the RFID Pi into the focused window.
// Windows, no install: one .exe (+ rfid_lan_typer.ini for the Pi address).
//
//  - polls http://<pi>/api/lan/pending every second
//  - "Send to PC (LAN)" on the Pi web page -> 3 s countdown, then types
//  - F8 anywhere -> types right away into the window you are in
//  - Esc while typing -> stop
// Each code is typed as Unicode characters (works whatever keyboard layout,
// Thai or English, is active), then Enter (optional), then the pause set on
// the web page so the target system takes the code before the next one.
#ifndef UNICODE
#define UNICODE
#endif
#define _UNICODE
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <winhttp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

#define ID_IP 101
#define ID_SAVE 102
#define ID_TYPE 103
#define ID_STATUS 104
#define ID_COUNT 105
#define HOTKEY_F8 1
#define TIMER_POLL 1
#define WM_APP_STATUS (WM_APP + 1)

static HWND gWnd, gIp, gStatus, gCountdownBox;
static wchar_t gHost[128] = L"192.168.10.58";
static volatile LONG gBusy = 0;
static wchar_t gIniPath[MAX_PATH];

// ------------------------------------------------------------------ HTTP --
static char *http(const wchar_t *method, const wchar_t *path, const char *body, DWORD *outLen) {
  char *result = NULL;
  DWORD total = 0;
  HINTERNET s = WinHttpOpen(L"RFID-LAN-Typer/1.0", WINHTTP_ACCESS_TYPE_NO_PROXY, NULL, NULL, 0);
  if (!s) return NULL;
  WinHttpSetTimeouts(s, 2000, 2000, 3000, 5000);
  wchar_t host[128];
  lstrcpynW(host, gHost, 128);
  INTERNET_PORT port = 80;
  wchar_t *colon = wcschr(host, L':');
  if (colon) { *colon = 0; port = (INTERNET_PORT)_wtoi(colon + 1); }
  HINTERNET c = WinHttpConnect(s, host, port, 0);
  HINTERNET r = c ? WinHttpOpenRequest(c, method, path, NULL, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, 0) : NULL;
  if (r) {
    const DWORD blen = body ? (DWORD)strlen(body) : 0;
    const wchar_t *hdr = body ? L"Content-Type: application/json\r\n" : WINHTTP_NO_ADDITIONAL_HEADERS;
    if (WinHttpSendRequest(r, hdr, body ? (DWORD)-1L : 0, (LPVOID)body, blen, blen, 0) && WinHttpReceiveResponse(r, NULL)) {
      DWORD avail = 0;
      while (WinHttpQueryDataAvailable(r, &avail) && avail) {
        char *n = (char *)realloc(result, total + avail + 1);
        if (!n) break;
        result = n;
        DWORD got = 0;
        if (!WinHttpReadData(r, result + total, avail, &got)) break;
        total += got;
      }
      if (result) result[total] = 0;
    }
    WinHttpCloseHandle(r);
  }
  if (c) WinHttpCloseHandle(c);
  WinHttpCloseHandle(s);
  if (outLen) *outLen = total;
  return result;
}

// ------------------------------------------------------- tiny JSON bits --
static long jsonInt(const char *js, const char *key, long def) {
  char pat[64];
  snprintf(pat, sizeof pat, "\"%s\":", key);
  const char *p = strstr(js, pat);
  return p ? strtol(p + strlen(pat), NULL, 10) : def;
}
static int jsonBool(const char *js, const char *key, int def) {
  char pat[64];
  snprintf(pat, sizeof pat, "\"%s\":", key);
  const char *p = strstr(js, pat);
  if (!p) return def;
  p += strlen(pat);
  return strncmp(p, "true", 4) == 0;
}
// items: ["A","B",...] -> array of malloc'd strings
static int jsonItems(const char *js, char ***out) {
  const char *p = strstr(js, "\"items\":[");
  *out = NULL;
  if (!p) return 0;
  p += 9;
  int n = 0, cap = 0;
  char **arr = NULL;
  while (*p && *p != ']') {
    if (*p != '"') { ++p; continue; }
    ++p;
    char *v = (char *)malloc(strlen(p) + 1);
    int k = 0;
    while (*p && *p != '"') {
      if (*p == '\\' && p[1]) {
        ++p;
        if (*p == 'u' && p[1] && p[2] && p[3] && p[4]) {
          char hex[5] = {p[1], p[2], p[3], p[4], 0};
          long cp = strtol(hex, NULL, 16);
          v[k++] = cp < 128 ? (char)cp : '?';
          p += 5;
          continue;
        }
        v[k++] = *p == 'n' ? '\n' : *p == 't' ? '\t' : *p;
        ++p;
        continue;
      }
      v[k++] = *p++;
    }
    v[k] = 0;
    if (*p == '"') ++p;
    if (n == cap) { cap = cap ? cap * 2 : 64; arr = (char **)realloc(arr, cap * sizeof(char *)); }
    arr[n++] = v;
  }
  *out = arr;
  return n;
}

// ---------------------------------------------------------------- typing --
static void status(const wchar_t *fmt, ...) {
  wchar_t *buf = (wchar_t *)malloc(512 * sizeof(wchar_t));
  va_list ap;
  va_start(ap, fmt);
  _vsnwprintf(buf, 511, fmt, ap);
  va_end(ap);
  buf[511] = 0;
  PostMessageW(gWnd, WM_APP_STATUS, 0, (LPARAM)buf);
}

static int stopRequested(void) { return (GetAsyncKeyState(VK_ESCAPE) & 0x8000) != 0; }

static void sendUnicodeChar(wchar_t ch) {
  INPUT in[2];
  ZeroMemory(in, sizeof in);
  in[0].type = INPUT_KEYBOARD;
  in[0].ki.wScan = ch;
  in[0].ki.dwFlags = KEYEVENTF_UNICODE;
  in[1] = in[0];
  in[1].ki.dwFlags = KEYEVENTF_UNICODE | KEYEVENTF_KEYUP;
  SendInput(2, in, sizeof(INPUT));
}
static void sendEnter(void) {
  INPUT in[2];
  ZeroMemory(in, sizeof in);
  in[0].type = INPUT_KEYBOARD;
  in[0].ki.wVk = VK_RETURN;
  in[1] = in[0];
  in[1].ki.dwFlags = KEYEVENTF_KEYUP;
  SendInput(2, in, sizeof(INPUT));
}

// waits ms, stopping early on Esc; returns 0 if stopped
static int waitMs(int ms) {
  for (int t = 0; t < ms; t += 20) {
    if (stopRequested()) return 0;
    Sleep(20);
  }
  return 1;
}

static void reportDone(long id, int n) {
  char done[64];
  snprintf(done, sizeof done, "{\"id\":%ld,\"n\":%d}", id, n);
  free(http(L"POST", L"/api/lan/done", done, NULL));
}

// Types the list in js (answer of /api/lan/pending). countdown: seconds to
// wait first so the user can click into the target field.
static void runList(char *js, int countdown) {
  const long id = jsonInt(js, "id", 0);
  if (id == 0) { status(L"ไม่มีรายการรอพิมพ์"); return; }
  const int gap = (int)jsonInt(js, "gap", 1500);
  const int enter = jsonBool(js, "enter", 1);
  char **items = NULL;
  const int n = jsonItems(js, &items);
  if (n == 0) { reportDone(id, 0); status(L"ไม่มีค่าใหม่บน Pi"); return; }
  int typed = 0, cancelled = 0;
  for (int s = countdown; s > 0 && !cancelled; --s) {
    status(L"จะพิมพ์ %d ค่า ใน %d วิ - คลิกช่องที่จะใส่ค่า (Esc = ยกเลิก)", n, s);
    if (!waitMs(1000)) cancelled = 1;
  }
  for (int i = 0; i < n && !cancelled; ++i) {
    status(L"กำลังพิมพ์ %d / %d   (Esc = หยุด)", i + 1, n);
    for (const char *c = items[i]; *c; ++c) {
      sendUnicodeChar((wchar_t)(unsigned char)*c);
      Sleep(4);
    }
    if (enter) { Sleep(10); sendEnter(); }
    typed = i + 1;
    if (!waitMs(gap > 0 ? gap : 30)) cancelled = 1;
  }
  reportDone(id, typed);  // typed ones are not sent again; the rest can be sent again
  if (typed == n) status(L"พิมพ์ครบ %d ค่าแล้ว", n);
  else if (typed == 0) status(L"ยกเลิกแล้ว - ยังไม่ได้พิมพ์");
  else status(L"หยุดที่ %d / %d (ที่เหลือ กดส่งใหม่ได้)", typed, n);
  for (int i = 0; i < n; ++i) free(items[i]);
  free(items);
}

typedef struct { int mode; } JobArg;  // 0 poll (web request), 1 F8, 2 button

static DWORD WINAPI job(LPVOID param) {
  const int mode = ((JobArg *)param)->mode;
  free(param);
  if (mode != 0) free(http(L"POST", L"/api/lan/send", "{}", NULL));  // F8 / button: ask for the list now
  char *js = http(L"GET", L"/api/lan/pending", NULL, NULL);
  if (!js) {
    status(L"ต่อ Pi ไม่ได้ (%s) - เช็ก IP / สาย LAN", gHost);
  } else if (mode == 0 && jsonInt(js, "id", 0) == 0) {
    status(L"พร้อม - กด \"ส่งเข้าคอม (LAN)\" บนเว็บ หรือกด F8 ในช่องที่จะใส่ค่า");
  } else {
    int countdown = mode == 1 ? 0 : 3;
    if (mode == 0 && SendMessageW(gCountdownBox, BM_GETCHECK, 0, 0) != BST_CHECKED) countdown = 0;
    runList(js, countdown);
  }
  free(js);
  InterlockedExchange(&gBusy, 0);
  return 0;
}

static void startJob(int mode) {
  if (InterlockedCompareExchange(&gBusy, 1, 0) != 0) return;
  JobArg *a = (JobArg *)malloc(sizeof(JobArg));
  a->mode = mode;
  CloseHandle(CreateThread(NULL, 0, job, a, 0, NULL));
}

// ------------------------------------------------------------------- UI --
static void loadIni(void) {
  GetModuleFileNameW(NULL, gIniPath, MAX_PATH);
  wchar_t *dot = wcsrchr(gIniPath, L'.');
  if (dot) lstrcpyW(dot, L".ini");
  GetPrivateProfileStringW(L"pi", L"host", L"192.168.10.58", gHost, 128, gIniPath);
}
static void saveIni(void) { WritePrivateProfileStringW(L"pi", L"host", gHost, gIniPath); }

static LRESULT CALLBACK WndProc(HWND h, UINT msg, WPARAM wp, LPARAM lp) {
  switch (msg) {
    case WM_CREATE: {
      HFONT f = (HFONT)GetStockObject(DEFAULT_GUI_FONT);
      NONCLIENTMETRICSW m = {sizeof m};
      if (SystemParametersInfoW(SPI_GETNONCLIENTMETRICS, sizeof m, &m, 0)) f = CreateFontIndirectW(&m.lfMessageFont);
      HWND w;
      w = CreateWindowW(L"STATIC", L"Pi IP:", WS_CHILD | WS_VISIBLE, 12, 15, 50, 20, h, NULL, NULL, NULL); SendMessageW(w, WM_SETFONT, (WPARAM)f, 1);
      gIp = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", gHost, WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL, 62, 12, 170, 24, h, (HMENU)ID_IP, NULL, NULL); SendMessageW(gIp, WM_SETFONT, (WPARAM)f, 1);
      w = CreateWindowW(L"BUTTON", L"บันทึก", WS_CHILD | WS_VISIBLE, 240, 11, 70, 26, h, (HMENU)ID_SAVE, NULL, NULL); SendMessageW(w, WM_SETFONT, (WPARAM)f, 1);
      gCountdownBox = CreateWindowW(L"BUTTON", L"สั่งจากเว็บ: นับถอยหลัง 3 วิ ก่อนพิมพ์ (ให้คลิกช่องปลายทางทัน)", WS_CHILD | WS_VISIBLE | BS_AUTOCHECKBOX, 12, 46, 400, 22, h, (HMENU)ID_COUNT, NULL, NULL); SendMessageW(gCountdownBox, WM_SETFONT, (WPARAM)f, 1);
      SendMessageW(gCountdownBox, BM_SETCHECK, BST_CHECKED, 0);
      w = CreateWindowW(L"BUTTON", L"พิมพ์เลย (F8)", WS_CHILD | WS_VISIBLE, 12, 74, 130, 30, h, (HMENU)ID_TYPE, NULL, NULL); SendMessageW(w, WM_SETFONT, (WPARAM)f, 1);
      w = CreateWindowW(L"STATIC", L"F8 = พิมพ์ทันทีในช่องที่เคอร์เซอร์อยู่   Esc = หยุด", WS_CHILD | WS_VISIBLE, 152, 81, 290, 20, h, NULL, NULL, NULL); SendMessageW(w, WM_SETFONT, (WPARAM)f, 1);
      gStatus = CreateWindowW(L"STATIC", L"กำลังเชื่อม Pi...", WS_CHILD | WS_VISIBLE | SS_LEFT, 12, 114, 430, 40, h, (HMENU)ID_STATUS, NULL, NULL); SendMessageW(gStatus, WM_SETFONT, (WPARAM)f, 1);
      RegisterHotKey(h, HOTKEY_F8, MOD_NOREPEAT, VK_F8);
      SetTimer(h, TIMER_POLL, 1000, NULL);
      return 0;
    }
    case WM_COMMAND:
      if (LOWORD(wp) == ID_SAVE) {
        GetWindowTextW(gIp, gHost, 128);
        saveIni();
        SetWindowTextW(gStatus, L"บันทึก IP แล้ว");
      } else if (LOWORD(wp) == ID_TYPE) {
        startJob(2);  // button: 3 s to click into the target window
      }
      return 0;
    case WM_HOTKEY:
      if (wp == HOTKEY_F8) startJob(1);
      return 0;
    case WM_TIMER:
      if (wp == TIMER_POLL) startJob(0);
      return 0;
    case WM_APP_STATUS: {
      wchar_t *text = (wchar_t *)lp;
      SetWindowTextW(gStatus, text);
      free(text);
      return 0;
    }
    case WM_DESTROY:
      UnregisterHotKey(h, HOTKEY_F8);
      PostQuitMessage(0);
      return 0;
  }
  return DefWindowProcW(h, msg, wp, lp);
}

int WINAPI wWinMain(HINSTANCE inst, HINSTANCE prev, PWSTR cmd, int show) {
  (void)prev; (void)cmd;
  loadIni();
  WNDCLASSW wc = {0};
  wc.lpfnWndProc = WndProc;
  wc.hInstance = inst;
  wc.hCursor = LoadCursor(NULL, IDC_ARROW);
  wc.hbrBackground = (HBRUSH)(COLOR_BTNFACE + 1);
  wc.lpszClassName = L"RfidLanTyper";
  wc.hIcon = LoadIcon(NULL, IDI_APPLICATION);
  RegisterClassW(&wc);
  gWnd = CreateWindowExW(WS_EX_TOPMOST, L"RfidLanTyper", L"RFID LAN Typer", WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX,
                         CW_USEDEFAULT, CW_USEDEFAULT, 470, 205, NULL, NULL, inst, NULL);
  ShowWindow(gWnd, show);
  MSG m;
  while (GetMessageW(&m, NULL, 0, 0)) {
    TranslateMessage(&m);
    DispatchMessageW(&m);
  }
  return 0;
}
