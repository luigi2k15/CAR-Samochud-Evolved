
from typing import Tuple, List, Dict
from collections.abc import Callable
from math import sqrt, sin, radians
from matplotlib import pyplot as plt
import random

import time

class Car:
    name : str
    # general parameters
    mass: float # kg
    wheel_radius: float # m
    # engine parameters
    engine_torque : Tuple[Tuple[float, float]] # tabela [[rad/s], [Nm]]
    engine_speed_range : Tuple[float, float] # [rad/s, rad/s]
    engine_friction : float # Nm
    engine_dynamic_friction : float # Nm/(rad/s)
    engine_brake_torque : float # Nm
    engine_burn_efficiency : Tuple[Tuple[float, float]] # [[0-1](K), [0-1](efficiency)]
    # fuel energy density [J/l]
    fuel_energy_density : float
    # transmission parameters
    transmission_gear_ratios : Tuple[float]
    transmission_number_of_gears : int
    diff_gear_ratio : float
    # drag estimation
    drag_acceleration : Callable[[float], float] # f(velocity) -> negative acceleration
    # Precalculated simulation values

    def __init__(self, name: str):
        self.name = name


def get_pigeon() -> Car:
    rpm2w = lambda r: r*0.104719755
    pigeon = Car("Pigeon")
    # general parameters
    pigeon.mass = 501
    pigeon.wheel_radius = 0.243
    # engine parameters
    pigeon.engine_torque = (
        (rpm2w(    0),  0.0),
        (rpm2w(  500), 28.8),
        (rpm2w( 1000), 38.0),
        (rpm2w( 2000), 50.6),
        (rpm2w( 3000), 56.3),
        (rpm2w( 4000), 58.6),
        (rpm2w( 5000), 59.7),
        (rpm2w( 6000), 56.3),
        (rpm2w( 7000), 40.2),
        (rpm2w( 8000), 24.0),
        (rpm2w( 9000), 13.0),
        (rpm2w(10000),  1.0)
    )
    pigeon.engine_speed_range = (rpm2w(780), rpm2w(6100))
    pigeon.engine_friction = 6.0
    pigeon.engine_dynamic_friction = 0.012
    pigeon.engine_brake_torque = 13.0
    pigeon.engine_burn_efficiency = (
        (0   ,  0.14),
        (0.05,  0.24),
        (0.4 ,  0.32),
        (0.7 ,  0.45),
        (1   ,  0.37)
    )
    # gasoline energy density
    pigeon.fuel_energy_density = 34.2 * 1e6
    # Transmission parameters
    pigeon.transmission_gear_ratios = (3.876, 1.79, 1.0)
    pigeon.transmission_number_of_gears = 3
    pigeon.diff_gear_ratio = 4.78
    # drag estimation
    pigeon.drag_acceleration = lambda v: -0.025306*v - 0.124267

    return pigeon


def get_240bx() -> Car:
    rpm2w = lambda r: r*0.104719755
    bx = Car("240bx")
    # general parameters
    bx.mass = 1311
    bx.wheel_radius = 0.305
    # engine parameters
    bx.engine_torque = (
        (rpm2w(   0),   0.0),
        (rpm2w( 500),  85.0),
        (rpm2w(1000), 145.0),
        (rpm2w(2000), 198.0),
        (rpm2w(3000), 233.0),
        (rpm2w(4000), 246.0),
        (rpm2w(4500), 246.0),
        (rpm2w(5000), 242.0),
        (rpm2w(5500), 228.0),
        (rpm2w(6000), 204.0),
        (rpm2w(7000), 149.0),
        (rpm2w(8000), 109.0),
        (rpm2w(9000),  72.0),
        (rpm2w(9500),  40.0)
    )
    bx.engine_speed_range = (rpm2w(650), rpm2w(6500))
    bx.engine_friction = 10.0
    bx.engine_dynamic_friction = 0.0235
    bx.engine_brake_torque = 55
    bx.engine_burn_efficiency = (
        (0   , 0.12),
        (0.05, 0.32),
        (0.4 , 0.44),
        (0.7 , 0.50),
        (1   , 0.34),
    )
    # gasoline energy density
    bx.fuel_energy_density = 34.2 * 1e6
    # Transmission parameters
    bx.transmission_gear_ratios = (3.32, 1.90, 1.31, 1.00, 0.84)
    bx.transmission_number_of_gears = 5
    bx.diff_gear_ratio = 3.92
    # drag estimation
    bx.drag_acceleration = lambda v: -0.000173*((v + 13.790106)**2) - 0.101504

    return bx


class Terrain:
    angle: Tuple[float]
    s: float

    def __init__(self, terrain_angles: List[float] | Tuple[float], distance_interval: float):
        self.angle = tuple(terrain_angles)
        self.s = distance_interval


class SimulationInput:
    # engine parameters
    throttle_subdivision : int
    engine_torque_approx : Tuple[Tuple[float, float, float]]
    engine_speed_range : Tuple[float, float]
    engine_friction : float
    engine_dynamic_friction : float
    engine_brake_torque : float
    engine_burn_efficiency_approx: Tuple[Tuple[float, float, float]]
    # fuel energy density [J/l]
    fuel_energy_density : float
    # transmission parameters
    transmission_gear_ratios : Tuple[float]
    transmission_number_of_gears : int
    diff_gear_ratio : float
    starting_gear: int
    # drag estimation
    drag_acceleration : Callable[[float], float]
    # Precalculated simulation values
    A: float
    B: float
    # Precalculated downward acceleration from terrain angle
    a_terr: Tuple[float]
    # Target speed and start speed
    set_speed: float
    V0: float

    def __init__(self, car: Car, terrain: Terrain, set_speed: float, V0: float, throttle_subdivision: int):
        self.throttle_subdivision = throttle_subdivision
        # Car
        self.engine_speed_range = car.engine_speed_range
        self.engine_friction = car.engine_friction
        self.engine_dynamic_friction = car.engine_dynamic_friction
        self.engine_brake_torque = car.engine_brake_torque
        self.fuel_energy_density = car.fuel_energy_density
        self.transmission_gear_ratios = car.transmission_gear_ratios
        self.transmission_number_of_gears = car.transmission_number_of_gears
        self.drag_acceleration = car.drag_acceleration
        self.A = car.diff_gear_ratio / (car.mass * car.wheel_radius)
        self.B = car.diff_gear_ratio / car.wheel_radius
        e = [0]*(len(car.engine_torque) - 1)
        x1 = 0
        y1 = 0
        x2 = 0
        y2 = 0
        a = 0
        b = 0
        for i in range(len(e)):
            x1 = car.engine_torque[i][0]
            x2 = car.engine_torque[i+1][0]
            y1 = car.engine_torque[i][1]
            y2 = car.engine_torque[i+1][1]
            a = (y1-y2) / (x1-x2)
            b = y1 - (a*x1)
            e[i] = (x2, a, b)
        self.engine_torque_approx = tuple(e)

        e = [0]*(len(car.engine_burn_efficiency))
        x1 = 0
        y1 = 0
        x2 = 0
        y2 = 0
        a = 0
        b = 0
        for i in range(len(e)-1):
            x1 = car.engine_burn_efficiency[i][0]
            x2 = car.engine_burn_efficiency[i+1][0]
            y1 = car.engine_burn_efficiency[i][1]
            y2 = car.engine_burn_efficiency[i+1][1]
            a = (y1-y2) / (x1-x2)
            b = y1 - (a*x1)
            e[i] = (x2, a, b)
        e[-1] = (1, car.engine_burn_efficiency[-1][1], 0)
        self.engine_burn_efficiency_approx = tuple(e)
        # Terrain
        self.a_terr = tuple([-9.81*sin(radians(d)) for d in list(terrain.angle)])
        self.distance_interval = terrain.s
        # Target speed and start speed
        self.set_speed = set_speed
        self.V0 = V0
        # fresh gearing issues
        self.starting_gear = -1
        self.gear_change_indicators = (self.engine_speed_range[0] + (self.engine_speed_range[1] - self.engine_speed_range[0])*0.1, self.engine_speed_range[1] - (self.engine_speed_range[1] - self.engine_speed_range[0])*0.1)
        w = self.gear_change_indicators[1] + 1
        while w > self.gear_change_indicators[1]:
            self.starting_gear += 1
            w = self.B * self.V0 * self.transmission_gear_ratios[self.starting_gear]
        

    def interp1_torque(self, w):
        if (w < self.engine_speed_range[0]) or (w > self.engine_speed_range[1]):
            return 0.0
        i_b = 0
        for i_b in range(len(self.engine_torque_approx)):
            if (self.engine_torque_approx[i_b][0] > w):
                break
        return (self.engine_torque_approx[i_b][1]*w) + self.engine_torque_approx[i_b][2]
    
    def interp1_burn_efficiency(self, K):
        i_b = 0
        for i_b in range(len(self.engine_burn_efficiency_approx)):
            if (self.engine_burn_efficiency_approx[i_b][0] >= K):
                break
        return (self.engine_burn_efficiency_approx[i_b][1]*K) + self.engine_burn_efficiency_approx[i_b][2]



class Solution (list):
    def corrective_measures(self, sim_inp:SimulationInput) -> None:
        mx = sim_inp.throttle_subdivision
        for i in range(len(self)):
            if self[i] < 0:
                self[i] = 0
            elif self[i] > mx:
                self[i] = mx

    def expand_to_size(self, n: int):
        l = len(self)
        solution = Solution([0]*n)
        for i in range(0, n):
            k = (i * l) // n
            solution[i] = self[k]
        return solution
    
    @staticmethod
    def generate_starting_solution(sim_inp: SimulationInput, method: int = 0):
        """
        Generates a solution. Hopefully.

        ```
        # number    method
        # 1         Simulation based, proportional regulator with random gain between [0.5 - 1.5]
        # other     Random
        ```
        
        
        :param sim_inp:  Simulation data common for all simulations, containing terrain data, car specifications and more.
        :type sim_inp: SimulationInput
        :param method: Generation method selection number
        :type method: int
        :return: Generated solution
        :rtype: Solution
        """

        solution = Solution([0]*len(sim_inp.a_terr))

        if method == 1:
            SQE_speed = 0
            fuel_used = 0
            last_V = sim_inp.V0
            V = sim_inp.V0
            generated_torque = 0
            w = 0 # engine speed in [rad/s]
            a = 0
            current_gear = sim_inp.starting_gear
            current_gear_ratio = 0
            current_throttle = 0

            random_Kp = random.random() + 0.5 # 0.5 <-> 1.5
            for k in range(len(solution)):
                solution[k] = int((sim_inp.set_speed - V) * random_Kp * sim_inp.throttle_subdivision)
                if solution[k] > sim_inp.throttle_subdivision:
                    solution[k] = sim_inp.throttle_subdivision
                elif solution[k] < 0:
                    solution[k] = 0

                current_gear_ratio = sim_inp.transmission_gear_ratios[current_gear]
                current_throttle = solution[k] / sim_inp.throttle_subdivision
                w = sim_inp.B * last_V * current_gear_ratio
                generated_torque = sim_inp.interp1_torque(w)
                a = sim_inp.A * current_gear_ratio * ((generated_torque*current_throttle) - sim_inp.engine_friction - (sim_inp.engine_dynamic_friction*w) - (sim_inp.engine_brake_torque * (current_throttle == 0))) + sim_inp.a_terr[k] + sim_inp.drag_acceleration(last_V)
                V = (last_V*last_V) + (2*a*sim_inp.distance_interval)
                if V < 0:
                    V = 0
                V = sqrt(V)
                t = (V - last_V) / a
                SQE_speed += (V - sim_inp.set_speed)**2 / 1000
                fuel_used += generated_torque * current_throttle * w * t / (sim_inp.interp1_burn_efficiency(current_throttle) * sim_inp.fuel_energy_density)
                last_V = V

                if (w > sim_inp.gear_change_indicators[1]) and current_gear != sim_inp.transmission_number_of_gears - 1:
                    current_gear += 1
                elif (w < sim_inp.gear_change_indicators[0]) and current_gear != 0:
                    current_gear -= 1

        else: # RaNdOm SoLuTiOn
            solution = Solution([random.randint(0, 15) for _ in range(len(sim_inp.a_terr))])
            a = 0
        
        return solution




def sim(sim_inp: SimulationInput, solution: Solution) -> Tuple[float, float, bool, Dict]:
    """
    Function simulating cars behaviour over given terrain with given throttle inputs.

    Returning dictionary containing vectors of values in every simulation step.

    ```python
    {
        "gaz"   : throttle values
        "bieg"  : gear number
        "w"     : engine rotation speed [rad/s]
        "a"     : acceleration [m/s^2]
        "dt"    : time of each section [s]
        "V"     : speed at the end of each section [m/s]
        "paliwo": fuel used during each section [l]
        "SQE_V" : square error of speed compared to target speed divided by 1000

    }
    ```

    
    :param sim_inp: Simulation data common for all simulations, containing terrain data, car specifications and more.
    :type sim_inp: SimulationInput
    :param solution: Solution to evaluate.
    :type solution: Solution
    :return: Sum of square errors / 1000, fuel used, whether solution is valid, dictionary full of useful stuff.
    :rtype: Tuple[float, float, bool, Dict]
    """
    if len(solution) != len(sim_inp.a_terr):
        solution = solution.expand_to_size(len(sim_inp.a_terr))

    return_dict = {"gaz":[], "bieg":[], "V":[], "w":[], "a":[], "dt":[], "paliwo":[], "SQE_V":[]}
    is_valid = True
    
    SQE_speed = 0
    fuel_used = 0
    last_V = sim_inp.V0
    V = sim_inp.V0
    generated_torque = 0
    w = 0 # engine speed in [rad/s]
    a = 0
    current_gear = sim_inp.starting_gear
    current_gear_ratio = 0
    current_throttle = 0
    for k in range(len(solution)):
        current_gear_ratio = sim_inp.transmission_gear_ratios[current_gear]
        current_throttle = solution[k] / sim_inp.throttle_subdivision
        w = sim_inp.B * last_V * current_gear_ratio
        generated_torque = sim_inp.interp1_torque(w)
        a = sim_inp.A * current_gear_ratio * ((generated_torque*current_throttle) - sim_inp.engine_friction - (sim_inp.engine_dynamic_friction*w) - (sim_inp.engine_brake_torque * (current_throttle == 0))) + sim_inp.a_terr[k] + sim_inp.drag_acceleration(last_V)
        V = (last_V*last_V) + (2*a*sim_inp.distance_interval)
        if V < 0:
            V = 0
            is_valid = False
        V = sqrt(V)
        t = (V - last_V) / a
        SQE_speed += (V - sim_inp.set_speed)**2 / 1000
        fuel_used += generated_torque * current_throttle * w * t / (sim_inp.interp1_burn_efficiency(current_throttle) * sim_inp.fuel_energy_density)
        last_V = V

        return_dict["gaz"].append(current_throttle)
        return_dict["bieg"].append(current_gear)
        return_dict["w"].append(w)
        return_dict["a"].append(a)
        return_dict["dt"].append(t)
        return_dict["V"].append(V)
        return_dict["paliwo"].append(generated_torque * current_throttle * w * t / (sim_inp.interp1_burn_efficiency(current_throttle) * sim_inp.fuel_energy_density))
        return_dict["SQE_V"].append((V - sim_inp.set_speed)**2 / 1000)

        if (w > sim_inp.gear_change_indicators[1]) and current_gear != sim_inp.transmission_number_of_gears - 1:
            current_gear += 1
        elif (w < sim_inp.gear_change_indicators[0]) and current_gear != 0:
            current_gear -= 1

        if (w > sim_inp.engine_speed_range[1]) or (w < sim_inp.engine_speed_range[0]):
            is_valid = False
        
    return SQE_speed, fuel_used, is_valid, return_dict






def main() -> None:

    random.seed(12)

    # p = get_pigeon()
    p = get_240bx()
    t = Terrain([5]*200, 2)
    inp = SimulationInput(p, t, 30, 5, 15)
    start = time.perf_counter()
    res = Solution.generate_starting_solution(inp, 1)
    end = time.perf_counter()
    dt = (end - start) * 1e3
    print("Starting solution timer: ", dt, " ms", sep='')

    start = time.perf_counter()
    s, f, v, dct = sim(inp, res)
    end = time.perf_counter()
    dt = (end - start) * 1e3

    print(f"Result:\n\tSSE_V: {s}\n\tfuel used: {f}\n\tis solution valid: {v}\nSimulation timer: {dt} ms")

    plt.figure()
    plt.subplot(1, 3, 1)
    plt.plot(dct["gaz"], label="gaz")
    plt.plot(dct["bieg"], label="bieg")
    plt.legend()
    plt.subplot(1, 3, 2)
    plt.plot(dct["w"], label="obroty")
    plt.legend()
    plt.subplot(1, 3, 3)
    plt.plot(dct["V"], label="prędkosc")
    plt.plot([inp.set_speed for _ in range(len(dct["V"]))], label="zadane")
    plt.legend()
    plt.show()






if __name__ == "__main__":
    main()
