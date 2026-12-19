from pyb import Pin, Timer
from time import ticks_us, ticks_diff
class Encoder :
    
    def __init__(self, tim, chA_pin, chB_pin):
        self.tim = tim
        self.tim.channel(1, Timer.ENC_AB, pin=chA_pin)
        self.tim.channel(2, Timer.ENC_AB, pin=chB_pin)
        self.prev_count = self.tim.counter()
        self.position   = 0     # Total accumulated position of the encoder
        self.delta      = 0     # Change in count between last two updates
        self.dt         = 0     # Amount of time between last two updates
        self.prev_time = ticks_us()

    def update(self):
        self.curr_count=self.tim.counter()
        self.delta=self.curr_count-self.prev_count
        full_range = self.tim.period() + 1
        half_range = full_range / 2
        if(self.delta<-half_range):
            self.delta+=full_range
        elif (self.delta> half_range):
            self.delta-=full_range
        self.position += self.delta
        self.current_time=ticks_us()
        self.dt = ticks_diff(self.current_time, self.prev_time) / 1_000_000
        self.prev_count = self.curr_count
        self.prev_time = self.current_time 

    def get_position(self):
        return self.position

   

    def get_velocity(self):
        return self.delta / self.dt if self.dt > 0 else 0.0
    
    def zero(self):
        self.position=0
        self.prev_count=self.tim.counter()
        self.prev_time = ticks_us()
        self.delta = 0
