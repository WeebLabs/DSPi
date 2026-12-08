#pragma once
#include <stdint.h>
#include <stddef.h>
typedef struct { volatile uint32_t data_cmd, tx_abrt_source, clr_tx_abrt, enable, tar; } i2c_hw_t;
typedef struct i2c_inst i2c_inst_t;
extern i2c_inst_t *const i2c0, *const i2c1;
i2c_hw_t *i2c_get_hw(i2c_inst_t *i);
size_t i2c_get_write_available(i2c_inst_t *i);
unsigned i2c_init(i2c_inst_t *i, unsigned baud);
void i2c_deinit(i2c_inst_t *i);
