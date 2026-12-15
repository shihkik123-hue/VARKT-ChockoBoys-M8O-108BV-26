"""
orbit_model.py - математическая модель выхода ракеты на орбиту (без графиков).
Формулы и обозначения - по документу «Физическая и математическая модель» (номера пунктов указаны в комментариях).

Модель: плоская полярная система координат с центром в центре планеты.
Вектор состояния: r (расстояние до центра), theta (угол), v_r (радиальная скорость),
v_t (тангенциальная скорость), m (масса ракеты), m_fuel (топливо работающей ступени).

Планеты: "kerbin" (для сравнения с KSP) и "earth" (та же ракета на Земле).
Фазы полёта (логика повторяет ksp_flight.py):
  ascent - набор высоты по программе тангажа до апоцентра TARGET_APO (на Земле - наведение до орбиты)
  coast  - пассивный полёт; нижняя ступень сброшена, после выхода из атмосферы считается время разгона
  circ   - разгон горизонтально до перицентра TARGET_PERI
"""
import csv
import math
import numpy as np

# ---------------- КОНСТАНТЫ (п. 5, 7, 9) ----------------
G = 6.6743e-11          # гравитационная постоянная, м^3/(кг*с^2)
g0 = 9.80665            # стандартное ускорение свободного падения, м/с^2
rho0 = 1.225            # плотность воздуха у поверхности, кг/м^3

PLANETS = {
    # mu - гравитационный параметр, R_E - радиус, H - масштаб высоты атмосферы,
    # omega - угловая скорость вращения, ATM_TOP - верх атмосферы, phi - широта старта, градусы
    "earth":  dict(MU=3.986004418e14, R_E=6371e3, H=8500.0, OMEGA=7.292115e-5, ATM_TOP=100e3, PHI=45.6),
    "kerbin": dict(MU=3.5316e12,      R_E=600e3,  H=5600.0, OMEGA=2 * math.pi / 21549.4, ATM_TOP=70e3, PHI=0.0),
}


def set_planet(name):
    """Переключает константы модели на выбранную планету."""
    global MU, M, R_E, R, H, OMEGA, ATM_TOP, PHI, COS_PHI
    p = PLANETS[name]
    MU, R_E, H, OMEGA, ATM_TOP, PHI = p["MU"], p["R_E"], p["H"], p["OMEGA"], p["ATM_TOP"], p["PHI"]
    M = MU / G                  # масса планеты, кг (из mu = G*M)
    R = R_E                     # второе имя радиуса (для plot_results.py)
    COS_PHI = math.cos(math.radians(PHI))
    if "set_program" in globals():
        set_program(name)


# ---------------- РАКЕТА (данные из data_ksp.py) ----------------
PAYLOAD = 940.0         # капсула и всё, что не отделяется, кг
STAGES = [              # от первой ступени к последней
    # Ступень 1: Mainsail, 4 бака X200-32
    dict(m_dry=14560.0, m_fuel=64000.0, thrust_vac=1500e3, thrust_asl=1380.8e3, isp_vac=310.0, isp_asl=285.0, Cd=0.5, d=2.5),
    # Ступень 2: Poodle, бак X200-32
    dict(m_dry=3790.0,  m_fuel=16000.0, thrust_vac=250e3,  thrust_asl=65.9e3,   isp_vac=350.0, isp_asl=90.0,  Cd=0.5, d=2.5),
    # Ступень 3: Terrier, бак FL-T800
    dict(m_dry=960.0,   m_fuel=4040.0,  thrust_vac=60e3,   thrust_asl=15.2e3,   isp_vac=345.0, isp_asl=85.0,  Cd=0.5, d=2.5),
]
# Cd = 0.5 и d = 2.5 м (площадь A = pi*d^2/4) - оценка, под данные KSP не подбиралась

# ---------------- ПРОГРАММА ПОЛЁТА ----------------
H_TURN_START = 1000.0   # начало разворота, м
TURN_EXP = 0.5
STEER_CIRC = "hold"     # разгон: "hold" - горизонтально с удержанием высоты, "prograde" - по скорости
THROTTLE_NEAR_APO = 0.3
THROTTLE_NEAR_PERI = 0.2
H_GUIDE = 50e3          # Земля: выше этой высоты тангаж даёт наведение
TAU = 60.0              # "мягкость" наведения, с


def set_program(planet):
    """Программа полёта для выбранной планеты."""
    global H_TURN_END, TURN_EXP, TARGET_APO, TARGET_PERI, GUIDED
    if planet == "earth":
        H_TURN_END, TURN_EXP, TARGET_APO, TARGET_PERI, GUIDED = 130e3, 0.5, 200e3, 190e3, True
    else:               # Кербин: то же, что делает ksp_flight.py
        H_TURN_END, TURN_EXP, TARGET_APO, TARGET_PERI, GUIDED = 55e3, 0.5, 80e3, 75e3, False


set_planet("earth")

DT = 0.05
T_MAX = 2000.0


# ---------------- ФИЗИКА ----------------
def pitch_deg(h):
    if h < H_TURN_START:
        return 90.0
    k = min(1.0, (h - H_TURN_START) / (H_TURN_END - H_TURN_START))
    return max(0.0, 90.0 - 90.0 * k ** TURN_EXP)


def air_density(h):
    """п. 7: rho(h) = rho0 * exp(-h/H), отрицательная высота заменяется нулём"""
    h = max(0.0, h)
    return rho0 * math.exp(-h / H) if h < ATM_TOP else 0.0


def engine(st, h, thr_frac):
    """п. 2 и 10: тяга и удельный импульс - интерполяция между поверхностью и вакуумом
    по отношению rho/rho0. Возвращает тягу T, Isp и расход топлива m_dot = T/(Isp*g0)."""
    k = max(0.0, min(1.0, air_density(h) / rho0))
    T = thr_frac * (st["thrust_vac"] - (st["thrust_vac"] - st["thrust_asl"]) * k)
    isp = st["isp_vac"] - (st["isp_vac"] - st["isp_asl"]) * k
    return T, isp, T / (isp * g0)


def pitch_angle(r, vr, vt, m, T, mode):
    """Угол alpha тяги от местной горизонтали, рад (п. 8: 90 град - вертикально, 0 - горизонтально)."""
    if mode == "ascent":
        alpha = math.radians(pitch_deg(r - R_E))
        if GUIDED and r - R_E > H_GUIDE:       # наведение: держим нужную высоту
            a_need = (TARGET_APO - (r - R_E)) / TAU ** 2 - 2 * vr / TAU + MU / r ** 2 - vt ** 2 / r
            alpha = math.asin(max(-0.5, min(0.9, a_need * m / T)))
        return alpha
    if STEER_CIRC == "prograde":
        return math.atan2(vr, vt)
    return max(-0.6, min(0.6, -vr / 100.0))    # горизонтально с подруливанием по вертикали


def deriv(s, mode, stage, thrusting, thr_frac=1.0):
    """Правая часть системы из п. 13 (полярные координаты)."""
    r, theta, vr, vt, m, fuel = s
    h = r - R_E
    st = STAGES[min(stage, len(STAGES) - 1)]

    # п. 6: сопротивление, скорость относительно воздуха (атмосфера вращается с планетой)
    vt_rel = vt - OMEGA * r * COS_PHI
    v_rel = math.hypot(vr, vt_rel)
    if v_rel > 0:
        A = math.pi * st["d"] ** 2 / 4
        D = 0.5 * air_density(h) * st["Cd"] * A * v_rel ** 2
        D_r, D_t = D * vr / v_rel, D * vt_rel / v_rel
    else:
        D_r = D_t = 0.0

    # п. 2, 3: тяга и расход топлива
    T = alpha = mdot = 0.0
    if thrusting:
        T, isp, mdot = engine(st, h, thr_frac)
        alpha = pitch_angle(r, vr, vt, m, engine(st, h, 1.0)[0], mode)

    return np.array([
        vr,                                                              # dr/dt        (п. 4.3)
        vt / r,                                                          # dtheta/dt    (п. 4.4)
        (T * math.sin(alpha) - D_r) / m - MU / r ** 2 + vt ** 2 / r,    # dv_r/dt      (п. 4.1)
        (T * math.cos(alpha) - D_t) / m - vr * vt / r,                  # dv_t/dt      (п. 4.2)
        -mdot,                                                           # dm/dt        (п. 3)
        -mdot,                                                           # d(fuel)/dt   (п. 13)
    ])


def rk4(s, mode, stage, thr, dt, thr_frac=1.0):
    """п. 12: метод Рунге - Кутты 4-го порядка"""
    k1 = deriv(s, mode, stage, thr, thr_frac)
    k2 = deriv(s + dt / 2 * k1, mode, stage, thr, thr_frac)
    k3 = deriv(s + dt / 2 * k2, mode, stage, thr, thr_frac)
    k4 = deriv(s + dt * k3, mode, stage, thr, thr_frac)
    return s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


# ---------------- ОРБИТА ----------------
def orbit_params(r, vr, vt):
    """Апоцентр и перицентр (высоты над поверхностью): энергия и момент импульса."""
    eps = (vr * vr + vt * vt) / 2 - MU / r      # энергия на 1 кг
    L = r * vt                                   # момент импульса на 1 кг
    if eps >= 0:
        return math.inf, -R_E
    a = -MU / (2 * eps)
    e = math.sqrt(max(0.0, 1 + 2 * eps * L ** 2 / MU ** 2))
    return a * (1 + e) - R_E, a * (1 - e) - R_E


def time_to_apoapsis(r, vr, vt):
    """Время до апоцентра (задача двух тел, уравнение Кеплера)."""
    eps = (vr * vr + vt * vt) / 2 - MU / r
    if eps >= 0:
        return math.inf
    L = r * vt
    a = -MU / (2 * eps)
    e = math.sqrt(max(0.0, 1 + 2 * eps * L ** 2 / MU ** 2))
    if e < 1e-9:
        return 0.0
    cos_nu = max(-1.0, min(1.0, (L ** 2 / (MU * r) - 1) / e))
    nu = math.acos(cos_nu)
    if vr < 0:
        nu = 2 * math.pi - nu
    E = 2 * math.atan2(math.sqrt(1 - e) * math.sin(nu / 2), math.sqrt(1 + e) * math.cos(nu / 2))
    Mean = E - e * math.sin(E)
    n = math.sqrt(MU / a ** 3)
    return ((math.pi - Mean) % (2 * math.pi)) / n


def circ_burn_time(r, vr, vt, m, stage):
    """Время разгона до круговой орбиты: dV по vis-viva, затем Циолковский."""
    if stage >= len(STAGES):
        return 0.0
    apo, _ = orbit_params(r, vr, vt)
    ra = R_E + apo
    eps = (vr * vr + vt * vt) / 2 - MU / r
    a = -MU / (2 * eps)
    dv = math.sqrt(MU / ra) - math.sqrt(MU * (2 / ra - 1 / a))
    st = STAGES[stage]
    ve = st["isp_vac"] * g0
    flow = st["thrust_vac"] / ve
    m1 = m / math.exp(dv / ve)
    return (m - m1) / flow


# ---------------- ПОЛЁТ ----------------
def simulate():
    m0 = PAYLOAD + sum(st["m_dry"] + st["m_fuel"] for st in STAGES)
    # п. 11: старт на поверхности, скорость вращения планеты на широте старта
    s = np.array([R_E, 0.0, 0.0, OMEGA * R_E * COS_PHI, m0, STAGES[0]["m_fuel"]])
    stage, mode, t, n = 0, "ascent", 0.0, 0
    log, burn_time = [], None
    apo, peri = orbit_params(s[0], s[2], s[3])
    while t < T_MAX:
        thrusting = mode in ("ascent", "circ") and stage < len(STAGES)
        thr_frac = 1.0
        if mode == "ascent" and apo > 0.95 * TARGET_APO and not GUIDED:
            thr_frac = THROTTLE_NEAR_APO
        elif mode == "circ" and peri > 0.9 * TARGET_PERI:
            thr_frac = THROTTLE_NEAR_PERI
        s = rk4(s, mode, stage, thrusting, DT, thr_frac)
        t += DT
        n += 1
        r, theta, vr, vt, m, fuel = s
        h = r - R_E
        v_rel = math.hypot(vr, vt - OMEGA * r * COS_PHI)
        apo, peri = orbit_params(r, vr, vt)

        if thrusting and fuel <= 0:             # ступень выгорела - отделяем сухую массу
            s[4] += fuel - STAGES[stage]["m_dry"]   # fuel<0: за шаг сожгли лишнее, возвращаем
            stage += 1
            s[5] = STAGES[stage]["m_fuel"] if stage < len(STAGES) else 0.0

        if GUIDED and peri >= TARGET_PERI:      # Земля: орбита достигнута
            log.append((t, h, v_rel, s[4], apo, peri, mode))
            break
        if mode == "ascent" and apo >= TARGET_APO and not GUIDED:
            mode = "coast"
            if stage == 0:                      # как в ksp_flight.py: сбрасываем нижнюю ступень с остатком
                s[4] -= STAGES[0]["m_dry"] + max(s[5], 0.0)
                stage, s[5] = 1, STAGES[1]["m_fuel"]
        elif mode == "coast" and h >= ATM_TOP:
            if burn_time is None:
                burn_time = circ_burn_time(s[0], s[2], s[3], s[4], stage)
            if time_to_apoapsis(s[0], s[2], s[3]) <= burn_time / 2:
                mode = "circ"
        elif mode == "circ" and peri >= TARGET_PERI:
            log.append((t, h, v_rel, s[4], apo, peri, mode))
            break
        if h < 0:
            print("Ракета упала на поверхность")
            break
        if n % 10 == 0:
            log.append((t, h, v_rel, s[4], apo, peri, mode))
    return np.array([row[:6] for row in log], dtype=float), [row[6] for row in log]


def ideal_dv():
    """Идеальная dV (формула Циолковского, вакуум) для справки."""
    mm = PAYLOAD + sum(st["m_dry"] + st["m_fuel"] for st in STAGES)
    dv = 0.0
    for st in STAGES:
        m1 = mm - st["m_fuel"]
        dv += st["isp_vac"] * g0 * math.log(mm / m1)
        mm = m1 - st["m_dry"]
    return dv


def save_csv(data, path="model_data.csv"):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "h", "v", "m", "apo", "peri"])
        w.writerows(data.tolist())


if __name__ == "__main__":
    for planet in ("kerbin", "earth"):
        set_planet(planet)
        data, modes = simulate()
        t, h, v, m, apo, peri = data.T
        print(f"[{planet}] время {t[-1]:.0f} с, орбита {apo[-1]/1e3:.1f} x {peri[-1]/1e3:.1f} км, масса {m[-1]:.0f} кг")
    print(f"Идеальная dV (вакуум): {ideal_dv():.0f} м/с")
