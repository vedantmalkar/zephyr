/*
 * Copyright (c) 2026 RISE Lab, IIT Madras
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT shakti_i2c

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(i2c_shakti, CONFIG_I2C_LOG_LEVEL);

struct i2c_shakti_regs {
	uint32_t prescale; /* 0x00 */
	uint32_t _reserved0;
	uint32_t control; /* 0x08 command on write, control on read */
	uint32_t _reserved1;
	uint32_t data; /* 0x10 */
	uint32_t _reserved2;
	uint32_t status; /* 0x18 */
	uint32_t _reserved3;
	uint32_t _unused[6]; /* 0x20 to 0x34 */
	uint32_t scl;        /* 0x38 */
	uint32_t _reserved4;
};

/* control register bits */
#define I2C_PIN 0x80
#define I2C_ESO 0x40
#define I2C_ENI 0x08
#define I2C_STA 0x04
#define I2C_STO 0x02
#define I2C_ACK 0x01

/* status register bits */
#define I2C_STS_PIN 0x80 /* clear when the byte is complete */
#define I2C_STS_BER 0x10
#define I2C_STS_LRB 0x08 /* clear when the target acknowledge */
#define I2C_STS_AAS 0x04
#define I2C_STS_LAB 0x02
#define I2C_STS_BB  0x01

#define I2C_CMD_START (I2C_PIN | I2C_ESO | I2C_STA | I2C_ACK)
#define I2C_CMD_STOP  (I2C_PIN | I2C_ESO | I2C_STO | I2C_ACK)
#define I2C_CMD_IDLE  (I2C_PIN | I2C_ESO | I2C_ACK)
#define I2C_CMD_NACK  (I2C_ESO)

#define I2C_PRESCALE_STD 0x1F
#define I2C_SCL_STD      0x91

#define I2C_SETTLE_US  20000
#define I2C_POLL_US    1000
#define I2C_TIMEOUT_US 100000
#define I2C_STOP_US    5000

struct i2c_shakti_config {
	uintptr_t base;
};

struct i2c_shakti_data {
	struct k_mutex lock;
};

static int i2c_shakti_wait_pin(volatile struct i2c_shakti_regs *regs)
{
	uint32_t elapsed = 0;

	k_busy_wait(I2C_SETTLE_US);

	while (regs->status & I2C_STS_PIN) {
		if (elapsed >= I2C_TIMEOUT_US) {
			return -ETIMEDOUT;
		}
		k_busy_wait(I2C_POLL_US);
		elapsed += I2C_POLL_US;
	}

	return 0;
}

static void i2c_shakti_stop(volatile struct i2c_shakti_regs *regs)
{
	regs->control = I2C_CMD_STOP;
	k_busy_wait(I2C_STOP_US);
}

static int i2c_shakti_start(volatile struct i2c_shakti_regs *regs, uint16_t addr, bool read)
{
	regs->data = (addr << 1) | (read ? 1U : 0U);
	regs->control = I2C_CMD_START;

	if (i2c_shakti_wait_pin(regs)) {
		return -ETIMEDOUT;
	}

	if (regs->status & I2C_STS_LRB) {
		return -ENXIO;
	}

	return 0;
}

static int i2c_shakti_write(volatile struct i2c_shakti_regs *regs, const uint8_t *buf, uint32_t len)
{
	for (uint32_t i = 0; i < len; i++) {
		regs->data = buf[i];

		if (i2c_shakti_wait_pin(regs)) {
			return -ETIMEDOUT;
		}
		if (regs->status & I2C_STS_LRB) {
			return -EIO;
		}
	}

	return 0;
}

/*
 * reading data register returns the previous byte and clocks next
 */
static int i2c_shakti_read(volatile struct i2c_shakti_regs *regs, uint8_t *buf, uint32_t len)
{
	if (len == 0U) {
		i2c_shakti_stop(regs);
		return 0;
	}

	if (len == 1U) {
		regs->control = I2C_CMD_NACK;
	}

	(void)regs->data;
	for (uint32_t i = 0; i < len; i++) {
		if (i2c_shakti_wait_pin(regs)) {
			return -ETIMEDOUT;
		}

		if (i == len - 1U) {
			regs->control = I2C_CMD_STOP;
		} else if (i == len - 2U) {
			regs->control = I2C_CMD_NACK;
		}
		buf[i] = regs->data;
	}

	k_busy_wait(I2C_STOP_US);

	return 0;
}

static int i2c_shakti_configure(const struct device *dev, uint32_t dev_config)
{
	const struct i2c_shakti_config *cfg = dev->config;
	volatile struct i2c_shakti_regs *regs = (volatile struct i2c_shakti_regs *)cfg->base;

	if (!(dev_config & I2C_MODE_CONTROLLER)) {
		return -ENOTSUP;
	}

	if (I2C_SPEED_GET(dev_config) != I2C_SPEED_STANDARD) {
		return -ENOTSUP;
	}

	regs->prescale = I2C_PRESCALE_STD;
	regs->scl = I2C_SCL_STD;

	return 0;
}

static int i2c_shakti_transfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs,
			       uint16_t addr)
{
	const struct i2c_shakti_config *cfg = dev->config;
	struct i2c_shakti_data *data = dev->data;
	volatile struct i2c_shakti_regs *regs = (volatile struct i2c_shakti_regs *)cfg->base;
	bool open = false;
	int ret = 0;

	if (num_msgs == 0) {
		return 0;
	}

	for (uint8_t i = 1; i < num_msgs; i++) {
		if (!i2c_is_stop_op(&msgs[i - 1]) &&
		    (i2c_is_restart_op(&msgs[i]) || i2c_is_read_op(&msgs[i - 1]) ||
		     i2c_is_read_op(&msgs[i]))) {
			return -ENOTSUP;
		}
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	for (uint8_t i = 0; i < num_msgs; i++) {
		struct i2c_msg *msg = &msgs[i];
		bool read = (msg->flags & I2C_MSG_READ) != 0;

		if (!open) {
			ret = i2c_shakti_start(regs, addr, read);
			if (ret) {
				goto stop;
			}
			open = true;
		}

		if (read) {
			ret = i2c_shakti_read(regs, msg->buf, msg->len);
			open = false;
		} else {
			ret = i2c_shakti_write(regs, msg->buf, msg->len);
		}
		if (ret) {
			goto stop;
		}

		if (open && i2c_is_stop_op(msg)) {
			i2c_shakti_stop(regs);
			open = false;
		}
	}

	if (open) {
		i2c_shakti_stop(regs);
	}

	k_mutex_unlock(&data->lock);
	return 0;

stop:
	/* reset the controller after failed transfer. */
	regs->control = I2C_CMD_STOP;
	regs->control = I2C_PIN;
	regs->control = I2C_CMD_IDLE;
	k_busy_wait(I2C_STOP_US);
	k_mutex_unlock(&data->lock);

	return ret;
}

static int i2c_shakti_init(const struct device *dev)
{
	const struct i2c_shakti_config *cfg = dev->config;
	struct i2c_shakti_data *data = dev->data;
	volatile struct i2c_shakti_regs *regs = (volatile struct i2c_shakti_regs *)cfg->base;

	k_mutex_init(&data->lock);

	regs->prescale = I2C_PRESCALE_STD;
	regs->scl = I2C_SCL_STD;
	regs->control = I2C_PIN;
	regs->control = I2C_CMD_IDLE;

	return 0;
}

static DEVICE_API(i2c, i2c_shakti_driver_api) = {
	.configure = i2c_shakti_configure,
	.transfer = i2c_shakti_transfer,
};

#define I2C_SHAKTI_INIT(n)                                                                         \
	static struct i2c_shakti_data i2c_shakti_data_##n;                                         \
	static const struct i2c_shakti_config i2c_shakti_cfg_##n = {                               \
		.base = DT_INST_REG_ADDR(n),                                                       \
	};                                                                                         \
	I2C_DEVICE_DT_INST_DEFINE(n, i2c_shakti_init, NULL, &i2c_shakti_data_##n,                  \
				  &i2c_shakti_cfg_##n, POST_KERNEL, CONFIG_I2C_INIT_PRIORITY,      \
				  &i2c_shakti_driver_api);

DT_INST_FOREACH_STATUS_OKAY(I2C_SHAKTI_INIT)
