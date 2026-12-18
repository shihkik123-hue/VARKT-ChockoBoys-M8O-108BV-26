"""
ФАЙЛ 2 из 2: plot_results.py - строит графики.
Берёт результат модели из orbit_model.py и (если есть) данные KSP из ksp_data.csv.
Запуск: python plot_results.py
"""
import os
import csv
import numpy as np
import matplotlib.pyplot as plt

import orbit_model as M


def load_ksp(path="ksp_data.csv"):
    if not os.path.exists(path):
        return None
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f)) # делаем список строк
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]} # делаем словарь столбцов


def run_model(planet): # считает полёт на выбранной планете и возвращает словарь массивов
    M.set_planet(planet) # выбирает параметры планеты и программу полёта
    data, _ = M.simulate() # возвращает таблицу чисел и список фаз полёта
    return dict(zip(("t", "h", "v", "m", "apo", "peri"), data.T)) # связываем переменные с их массивами


PARAMS = (("h", "Высота", "км", 1e-3), ("v", "Скорость", "м/с", 1.0), ("m", "Масса", "кг", 1.0)) # описывает три величины, которые рисуем


def errors(mod, ksp, key): # погрешность модели относительно KSP на общем участке времени
    t_end = min(mod["t"][-1], ksp["t"][-1]) # последняя секунда выполнения
    t = ksp["t"][(ksp["t"] >= 2.0) & (ksp["t"] <= t_end)] # время должно быть не раньше 2 с и не позже t_end
    ref = np.interp(t, ksp["t"], ksp[key]) # значения из KSP для выбранных моментов t
    diff = np.interp(t, mod["t"], mod[key]) - ref # находим разницу между моделью и игрой
    rel = np.abs(diff) / np.max(np.abs(ref)) * 100   # переводим разницу в % от максимума KSP
    return t, diff, rel


def report(name, mod, ksp): # проходит по высоте, скорости и массе
    print(f"\n=== {name} против KSP ===")
    for key, label, unit, k in PARAMS:
        t, diff, rel = errors(mod, ksp, key)
        print(f"{label}: средняя абс. {np.mean(np.abs(diff)) * k:.1f} {unit}, " # среднее абсолютное отклонение
              f"макс. {np.max(np.abs(diff)) * k:.1f} {unit} (на t = {t[np.argmax(np.abs(diff))]:.0f} с), " # самое большое абсолютное отклонение и время когда оно произошло
              f"средняя отн. {np.mean(rel):.1f} %, СКО {np.sqrt(np.mean(rel ** 2)):.1f} %") # среднее отклонение в процентах от максимума KSP и среднеквадратичная величина в %
    print(f"Сравнивался участок до t = {min(mod['t'][-1], ksp['t'][-1]):.0f} с") # до какого момента происходит сравнение


def main():
    ksp = load_ksp()
    models = [("Модель, Земля", run_model("earth"), "b"),
              ("Модель, Кербин", run_model("kerbin"), "g")]
    if ksp is None:
        print("ksp_data.csv не найден - рисую только модель, погрешность посчитать нельзя")

    fig, ax = plt.subplots(3, 2, figsize=(14, 10), sharex=True) # создаёт один рисунок с тремя строками и двумя столбцами
    for i, (key, label, unit, k) in enumerate(PARAMS):
        for name, mod, color in models:
            ax[i, 0].plot(mod["t"], mod[key] * k, color, label=name)
            # погрешность есть только для Кербина
            if ksp is not None and "Кербин" in name:
                t, _, rel = errors(mod, ksp, key)
                ax[i, 1].plot(t, rel, color, label=name)
        if ksp is not None:
            ax[i, 0].plot(ksp["t"], ksp[key] * k, "r", label="KSP")
        ax[i, 0].set_ylabel(f"{label}, {unit}")
        ax[i, 1].set_ylabel(f"Погрешность: {label.lower()}, %")
        for a in ax[i]:
            a.grid(True)
            if a.lines:
                a.legend()
    ax[0, 0].set_title("Параметры полёта")
    ax[0, 1].set_title("Погрешность модели (Кербин) относительно KSP")
    ax[2, 0].set_xlabel("Время, с")
    ax[2, 1].set_xlabel("Время, с")

    if ksp is not None:
        report("Модель, Кербин", models[1][1], ksp)
    plt.tight_layout()
    plt.savefig("comparison.png", dpi=120)
    plt.show()


if __name__ == "__main__":
    main()
