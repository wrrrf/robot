class Alpha_Beta:
    def __init__(self, a, b):
        self.a = a
        self.b = b
        self.xk_1 = 0
        self.vk_1 = 0
        self.xk = 0
        self.vk = 0
        self.rk = 0

    def apply_filter(self, value):
        self.xk = self.xk_1 + (self.vk_1 * 0.5)
        self.vk = self.vk_1
        
        self.rk = value - self.xk

        self.xk += self.a * self.rk
        self.vk += (self.b * self.rk) * 2

        self.xk_1 = self.xk
        self.vk_1 = self.vk

        return self.xk_1