import time
from rotary_irq_rp2 import RotaryIRQ

r = RotaryIRQ(pin_num_clk=3, 
              pin_num_dt=2, )
              
val_old = r.value()
while True:
    val_new = r.value()
    
    if val_old != val_new:
        val_old = val_new
        print('result =', val_new)
        
    time.sleep_ms(50)