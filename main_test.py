import motor_driver
import utime

a = motor_driver.encoder_motor(10, 11, 0, 1, reverse=False)

a.stop()

input("press any key to continue")

def main():
    
    a.set_speed(10)

    log_list = []
    end_time = utime.ticks_add(utime.ticks_ms(), 3000)
    start_time = utime.ticks_ms()
    while utime.ticks_diff(end_time, utime.ticks_ms()) > 0:
        a.update()
        log_list.append({
            "target_speed": a.target_speed, 
            "speed": a.get_speed(),
            "time": utime.ticks_diff(utime.ticks_ms(), start_time)
            })
        utime.sleep_ms(20)

    a.set_speed(20)

    end_time = utime.ticks_add(utime.ticks_ms(), 3000)
    while utime.ticks_diff(end_time, utime.ticks_ms()) > 0:
        a.update()
        log_list.append({
            "target_speed": a.target_speed, 
            "speed": a.get_speed(),
            "time": utime.ticks_diff(utime.ticks_ms(), start_time)
            })
        utime.sleep_ms(20)

    a.stop()

    print(a.count)

    with open("log.txt", "w") as log:
        for data_point in log_list:
            for key in data_point:
                log.write(f"{key}:{data_point[key]}, ")
            log.write("\n")

main()