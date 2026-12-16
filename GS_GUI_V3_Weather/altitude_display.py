"""Display-only, causal relative altitude smoothing for the live console."""


class AltitudeDisplay:
    # Unit measurement variance. Only the ratio of process to sensor noise
    # affects this visual smoothing. These are not calibrated uncertainties.
    def __init__(self):
        self.history = []
        self.time = None

    def update(self, points):
        """Consume every new packet before any plot decimation."""
        for i in range(len(self.history), len(points)):
            time, _, _, measured = points[i]
            if self.time is None or time - self.time > 2:
                self.h, self.v = measured, 0.
                self.a, self.b, self.c = 1., 0., 10000.
            else:
                dt = time - self.time
                # Constant rate with continuous white acceleration noise.
                q = 12.
                a = self.a + 2*dt*self.b + dt*dt*self.c + q*dt**3/3
                b = self.b + dt*self.c + q*dt**2/2
                c = self.c + q*dt
                kh, kv = a/(a+1), b/(a+1)
                predicted = self.h + dt*self.v
                innovation = measured - predicted
                self.h = predicted + kh*innovation
                self.v += kv*innovation
                # Joseph covariance update for a scalar altitude observation.
                self.a = (1-kh)**2*a + kh**2
                self.b = (1-kh)*(b-kv*a) + kh*kv
                self.c = c - 2*kv*b + kv**2*(a+1)
            self.time = time
            self.history.append(self.h)
        return self.history
