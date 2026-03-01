from machine import I2C, Pin

i2c = I2C(sda = 6, scl = 7, freq=40000, id=1)

addr=i2c.scan()[0]

data = i2c.readfrom_mem(addr, 0x0C, 2)

print(int.from_bytes(data))

