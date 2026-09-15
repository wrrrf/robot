import time
from yaqe import QuadratureEncoder

r = QuadratureEncoder(0, 10)
              
val_old = r.get_count()
while True:
    val_new = r.get_count()
    print('result =', val_new)
        
    time.sleep_ms(50)