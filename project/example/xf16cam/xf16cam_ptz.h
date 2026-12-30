#ifndef XF16CAM_PTZ_H
#define XF16CAM_PTZ_H
int xf16cam_ptz_start(void);
int xf16cam_ptz_submit(const char *direction);
int xf16cam_ptz_idle(void);

#define PTZ_IDLE_TIMEOUT_MS 10000

#endif