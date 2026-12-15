
import csv
import math
import time
import krpc

# --- программа полёта: ДОЛЖНА СОВПАДАТЬ с orbit_model.py ---
H_TURN_START = 1000.0
H_TURN_END = 55000.0
TURN_EXP = 0.5
TARGET_APO = 80000.0
TARGET_PERI = 75000.0
ATM_TOP = 70000.0
G0 = 9.80665


def pitch_deg(h):
    if h < H_TURN_START:
        return 90.0
    k = min(1.0, (h - H_TURN_START) / (H_TURN_END - H_TURN_START))
    return max(0.0, 90.0 - 90.0 * k ** TURN_EXP)


conn = krpc.connect(name="Orbit_Flight")
sc = conn.space_center
vessel = sc.active_vessel
body = vessel.orbit.body

# --- потоки данных (быстрее, чем дёргать свойства каждый раз) ---
ref = body.reference_frame                       # вращающаяся система координат планеты
flight = vessel.flight(ref)
met = conn.add_stream(getattr, vessel, "met")
alt = conn.add_stream(getattr, flight, "mean_altitude")
spd = conn.add_stream(getattr, flight, "speed")          # скорость относительно поверхности
mass = conn.add_stream(getattr, vessel, "mass")
apo = conn.add_stream(getattr, vessel.orbit, "apoapsis_altitude")
peri = conn.add_stream(getattr, vessel.orbit, "periapsis_altitude")

print(f"Тела: {body.name}, R = {body.equatorial_radius:.0f} м, "
      f"GM = {body.gravitational_parameter:.4e}, высота атмосферы = {body.atmosphere_depth:.0f} м")


def print_rocket(tag):
    """Печатает параметры текущей ступени - их надо перенести в STAGES модели."""
    print(f"[{tag}] масса = {vessel.mass:.0f} кг | сухая = {vessel.dry_mass:.0f} кг | "
          f"тяга (vac) = {vessel.max_vacuum_thrust/1000:.1f} кН | "
          f"тяга (текущая) = {vessel.available_thrust/1000:.1f} кН | "
          f"Isp = {vessel.specific_impulse:.0f} с | Isp(vac) = {vessel.vacuum_specific_impulse:.0f} с")


# файл пишется прямо во время полёта: данные не пропадут, даже если полёт прервётся
out = open("ksp_data.csv", "w", newline="")
writer = csv.writer(out)
writer.writerow(["t", "h", "v", "m", "apo", "peri"])
last_print = 0.0


def record():
    global last_print
    writer.writerow((met(), alt(), spd(), mass(), apo(), peri()))
    out.flush()
    if met() - last_print > 5:
        last_print = met()
        print(f"t={met():.0f} c | h={alt()/1000:.1f} км | вертик. скорость={flight.vertical_speed:.0f} м/с | "
              f"апо={apo()/1000:.1f} км | пери={peri()/1000:.0f} км")


# --- подготовка и старт ---
ap = vessel.auto_pilot
ap.reference_frame = vessel.surface_reference_frame
ap.engaged = True
ap.target_pitch_and_heading(90, 90)       # курс 90 = на восток
vessel.control.sas = False
vessel.control.throttle = 1.0
print_rocket("СТАРТ")
for i in (3, 2, 1):
    print(i)
    time.sleep(1)
vessel.control.activate_next_stage()      # пуск двигателей/отстыковка зажимов
print("Пуск!")

# --- подъём по программе тангажа ---
last_stage_time = 0.0
while apo() < TARGET_APO:
    h = alt()
    ap.target_pitch_and_heading(pitch_deg(h), 90)

    # автостейджинг: если тяги нет, а газ дан - выкидываем пустую ступень
    if vessel.available_thrust < 1.0 and vessel.control.throttle > 0 and met() - last_stage_time > 1.0:
        vessel.control.activate_next_stage()
        last_stage_time = met()
        time.sleep(0.2)
        print_rocket(f"СТУПЕНЬ при t={met():.0f} c")

    # плавное снижение газа у цели, чтобы не перелететь апоцентр
    if apo() > TARGET_APO * 0.95:
        vessel.control.throttle = 0.3
    record()
    time.sleep(0.1)

vessel.control.throttle = 0.0
print("Целевой апоцентр достигнут, двигатель выключен")

# сбрасываем нижнюю ступень сразу (даже с остатком топлива) и включаем двигатель 2-й ступени
time.sleep(1)
for _ in range(2):
    if vessel.available_thrust > 1000e3 or vessel.available_thrust < 1.0:    # ещё Mainsail или двигатель не включён
        vessel.control.activate_next_stage()
        last_stage_time = met()
        time.sleep(1.5)
print_rocket("ПОСЛЕ ОТДЕЛЕНИЯ")

# --- пассивный участок до выхода из атмосферы ---
ap.reference_frame = vessel.orbital_reference_frame
ap.target_direction = (0, 1, 0)           # програда
while alt() < ATM_TOP:
    record()
    time.sleep(0.2)

# --- расчёт круговой орбиты в апоцентре ---
mu = body.gravitational_parameter
r = body.equatorial_radius + apo()
a = vessel.orbit.semi_major_axis
v1 = math.sqrt(mu * (2 / r - 1 / a))
v2 = math.sqrt(mu / r)
dv = v2 - v1
F = vessel.available_thrust
isp = vessel.specific_impulse * G0
m1 = vessel.mass / math.exp(dv / isp)
burn_time = (vessel.mass - m1) / (F / isp)
print(f"dV для круговой орбиты: {dv:.0f} м/с, время работы: {burn_time:.0f} с")

# ждём апоцентра (без ускорения времени, чтобы запись шла в реальном темпе)
# если апоцентр уже пройден (начали падать) - включаем двигатель сразу
while vessel.orbit.time_to_apoapsis > burn_time / 2 and flight.vertical_speed > 0:
    ap.target_direction = (0, 1, 0)
    record()
    time.sleep(0.2)

# --- довыдача импульса ---
ap.reference_frame = vessel.surface_reference_frame
vessel.control.throttle = 1.0
burn_start = met()
while peri() < TARGET_PERI:
    # тяга горизонтально на восток с удержанием высоты (как STEER_CIRC = "hold" в модели)
    pitch = max(-0.6, min(0.6, -flight.vertical_speed / 100.0))
    ap.target_pitch_and_heading(math.degrees(pitch), 90)
    # двигателю нужно время запуститься, поэтому первые 3 с тягу не проверяем
    if vessel.thrust < 1.0 and met() - max(burn_start, last_stage_time) > 3.0:
        vessel.control.activate_next_stage()
        last_stage_time = met()
        print_rocket(f"СТУПЕНЬ при t={met():.0f} c")
    if alt() < 45000 and flight.vertical_speed < 0:
        print("Ракета падает, выход на орбиту не удался")
        break
    if peri() > TARGET_PERI * 0.9:
        vessel.control.throttle = 0.2
    record()
    time.sleep(0.1)
vessel.control.throttle = 0.0
record()
print(f"Орбита: апоцентр {apo()/1000:.1f} км, перицентр {peri()/1000:.1f} км")

out.close()
print("Данные сохранены в ksp_data.csv - теперь запустите plot_results.py")
