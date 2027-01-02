/* Host-test subset of tinkerglass SDK 1.5.0 tg_contract.h (device builds use the real SDK). */
#ifndef TG_CONTRACT_H
#define TG_CONTRACT_H

#define TG_SDK_MAJOR 1
#define TG_SDK_MINOR 5
#define TG_SDK_PATCH 0
#define TG_SDK_VERSION "1.5.0"

#define TG_PATH_RUN "/tmp/falcon-tg-run"
#define TG_PATH_LOG "/data/tinkerglass/log"
#define TG_FILE_LOG "tinkerglass.log"
#define TG_FILE_GUI_HIDE "display/gui_hide"
#define TG_FILE_GUI_HIDDEN "display/gui_hidden"
#define TG_FILE_UI_BUSY "display/ui_busy"
#define TG_FILE_OVERLAY "display/overlay"
#define TG_FILE_OVERLAY_LOCK "display/overlay.lock"
#define TG_FILE_STREAM_SOCKET "stream.sock"
#define TG_HOME_STATUS "status"
#define TG_KEY_BACK_CODE 158

#define TG_LIMIT_LOG_BYTES 262144
#define TG_LIMIT_LOG_LINE 512
#define TG_LIMIT_MOD_MANIFEST_MAX 12288
#define TG_LIMIT_LINK_STREAM_CHUNK 65536

#define TG_SCREEN_W 1920
#define TG_SCREEN_H 1080

#endif /* TG_CONTRACT_H */
