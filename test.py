
from typing import Tuple, List
from collections.abc import Callable
from math import sqrt, sin, radians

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

    def __init__(self, car: Car, terrain: Terrain, set_speed: float, V0: float):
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



class Result:
    K: List[float]
    B: List[int]

    def __init__(self, K: List[int], B: List[int]):
        self.K = K
        self.B = B

    def expand_to_size(self, n: int):
        l = len(self.K);
        result = Result([0]*n, [0]*n)
        for i in range(0, n):
            k = (i * l) // n
            result.K[i] = self.K[k]
            result.B[i] = self.B[k]
        return result

    def __repr__(self):
        return ">K"+repr(self.K)+"\n B"+repr(self.B)
            




def sim(input: SimulationInput, result: Result) -> float:
    if len(result.K) != len(input.a_terr):
        result = result.expand_to_size(len(input.a_terr))
    
    SQE_speed = 0
    fuel_used = 0
    last_V = input.V0
    V = input.V0
    generated_torque = 0
    w = 0 # engine speed in [rad/s]
    a = 0
    current_gear_ratio = 0
    for k in range(len(result.K)):
        current_gear_ratio = input.transmission_gear_ratios[result.B[k]]
        w = input.B * last_V * current_gear_ratio
        generated_torque = input.interp1_torque(w)
        a = input.A * current_gear_ratio * ((generated_torque*result.K[k]) - input.engine_friction - (input.engine_dynamic_friction*w) - (input.engine_brake_torque * (result.K[k] == 0))) + input.a_terr[k] + input.drag_acceleration(last_V)
        V = sqrt((last_V*last_V) + (2*a*input.distance_interval))
        t = (V - last_V) / a
        SQE_speed += (V - input.set_speed)**2
        fuel_used += generated_torque * result.K[k] * w * t / (input.interp1_burn_efficiency(result.K[k]) * input.fuel_energy_density)
        last_V = V

    return SQE_speed + fuel_used

def sim_debug(input: SimulationInput, result: Result) -> float:
    if len(result.K) != len(input.a_terr):
        result = result.expand_to_size(len(input.a_terr))
    SQE_speed = 0
    fuel_used = 0
    last_V = input.V0
    V = input.V0
    generated_torque = 0
    w = 0 # engine speed in [rad/s]
    a = 0
    print("clear; clc; close all;\n\na = [",end='')
    current_gear_ratio = 0
    for k in range(len(result.K)):
        current_gear_ratio = input.transmission_gear_ratios[result.B[k]]
        w = input.B * last_V * current_gear_ratio
        generated_torque = input.interp1_torque(w)
        a = input.A * current_gear_ratio * ((generated_torque*result.K[k]) - input.engine_friction - (input.engine_dynamic_friction*w) - (input.engine_brake_torque*(result.K[k]==0))) + input.a_terr[k] + input.drag_acceleration(last_V)
        V = sqrt((last_V*last_V) + (2*a*input.distance_interval))
        t = (V - last_V) / a
        SQE_speed += (V - input.set_speed)**2
        fuel_used += generated_torque * result.K[k] * w * t / (input.interp1_burn_efficiency(result.K[k]) * input.fuel_energy_density)
        last_V = V


        print(k, result.K[k], result.B[k], w, a, V, (V - input.set_speed)**2, generated_torque * result.K[k] * w * t / (input.interp1_burn_efficiency(result.K[k]) * input.fuel_energy_density), input.set_speed, sep=', ', end='')
        
        if k == len(result.K)-1:
            print('];')
        else:
            print('; ', end='')
    print("k = a(:, 1);\nK = a(:, 2);\nB = a(:, 3);\nw = a(:, 4);\nacc = a(:, 5);\nV = a(:, 6);\nsqe_Speed = a(:, 7);\nf = a(:, 8);\nsp = a(:, 9);\n\nfigure; hold on;\nplot(k, sp, '--k');\nplot(k, V, '-r');\nplot(k, acc, '-b');\nlegend('Wartość zadana', 'Prędkość', 'Przyspieszenie');\nxlabel('k');\nylabel('[m/s] lub [m/s^2]');\ntitle('Prędkość');\n\nfigure; hold on;\nplot(k, K, '-r');\nplot(k, B, '-b');\nlegend('Gaz', 'Bieg (od 0)');\nxlabel('k');\ntitle('Rozwiązanie');\n\nfigure; hold on;\nplot(k, w, '-r');\nlegend('Obroty silnika');\nxlabel('k');\nylabel('[rad/s]');\ntitle('Obroty silnika');\n\nfigure;\nsubplot(1, 2, 1);\nplot(k, sqe_Speed, '-r');\ntitle('SSE prędkość');\nsubplot(1, 2, 2);\nplot(k, f, 'b');\ntitle('Zużycie paliwa');")
    return SQE_speed + fuel_used


def generate_starting_result(input: SimulationInput, length: int) -> Result:
    result = Result([0], [1])
    if len(result.K) != len(input.a_terr):
        result = result.expand_to_size(len(input.a_terr))
    
    SQE_speed = 0
    fuel_used = 0
    last_V = input.V0
    V = input.V0
    generated_torque = 0
    current_gear_ratio = input.transmission_gear_ratios[result.B[0]]
    w = input.B * last_V * current_gear_ratio
    a = 0
    gear_change_indicators = (input.engine_speed_range[0] + (input.engine_speed_range[1] - input.engine_speed_range[0])*0.1, input.engine_speed_range[1] - (input.engine_speed_range[1] - input.engine_speed_range[0])*0.1)
    for k in range(len(result.K)):
        if w > gear_change_indicators[1] and result.B[k] != input.transmission_number_of_gears-1:
            result.B[k] += 1
        elif w < gear_change_indicators[0] and result.B[k] != 0:
            result.B[k] -= 1
        if k != len(result.B)-1:
            result.B[k+1] = result.B[k]
        result.K[k] = (input.set_speed - V)
        if result.K[k] > 1:
            result.K[k] = 1
        elif result.K[k] < 0:
            result.K[k] = 0
        current_gear_ratio = input.transmission_gear_ratios[result.B[k]]
        w = input.B * last_V * current_gear_ratio
        generated_torque = input.interp1_torque(w)
        a = input.A * current_gear_ratio * ((generated_torque*result.K[k]) - input.engine_friction - (input.engine_dynamic_friction*w) - (input.engine_brake_torque*(result.K[k]==0))) + input.a_terr[k] + input.drag_acceleration(last_V)
        V = sqrt((last_V*last_V) + (2*a*input.distance_interval))
        t = (V - last_V) / a
        SQE_speed += (V - input.set_speed)**2
        fuel_used += generated_torque * result.K[k] * w * t / (input.interp1_burn_efficiency(result.K[k]) * input.fuel_energy_density)
        last_V = V

    return result.expand_to_size(length)







def main() -> None:

    p = get_pigeon()
    #p = get_240bx()
    t = Terrain([5]*200, 2)
    inp = SimulationInput(p, t, 30, 5)

    res = generate_starting_result(inp, 10)

    print('# ', sim_debug(inp, res), sep='')
    print('# ', sim(inp, res), sep='')


    # t = 0
    # n = 0
    # sec = 10
    # while t < sec*1e3:
    #     t1 = time.perf_counter_ns()
    #     sim(inp, res)
    #     t2 = time.perf_counter_ns()
    #     t += (t2-t1)/1e6
    #     n += 1

    # print(t/n, " ms", sep='')








if __name__ == "__main__":
    main()
