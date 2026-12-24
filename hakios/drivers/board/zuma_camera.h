/* zuma_camera.c (power, buses, the sensors) and zuma_camera_fe.c (receivers, front end, /dev/hakios-camera) */
#pragma once
void zcam_printf(const char *f, ...) __printflike(1, 2);
void zcam_lock(void);
void zcam_unlock(void);
bool zcam_sensor_up(unsigned camera);
void zcam_sensor_down(unsigned camera);
bool zcam_i2c_write(unsigned camera, uint16_t reg, const uint8_t *data, unsigned n);
bool zcam_i2c_read(unsigned camera, uint16_t reg, uint8_t *data, unsigned n);
void zcam_i2c_say(void);
bool zcam_lens_write(unsigned camera, uint8_t reg, const uint8_t *data, unsigned n);
bool zcam_lens_read(unsigned camera, uint8_t reg, uint8_t *data, unsigned n);
int zcam_fe_test(unsigned program);
void zcam_fe_init(void);
void hakios_camera_cmu_save(vm_offset_t cmu);
