import krpc
v = krpc.connect(name='Info').space_center.active_vessel
print("Масса:", v.mass, "сухая:", v.dry_mass)
for e in v.parts.engines:
    p = e.part
    print(p.title, "| включается в ступени", p.stage, "| отделяется в", p.decouple_stage,
          "| тяга vac", e.max_vacuum_thrust, "| тяга у земли", e.max_thrust,
          "| Isp vac", e.vacuum_specific_impulse, "| Isp у земли", e.kerbin_sea_level_specific_impulse)
stages = {}
for p in v.parts.all:
    s = stages.setdefault(p.decouple_stage, [0, 0])
    s[0] += p.mass
    s[1] += p.dry_mass
for k, (m, d) in sorted(stages.items(), reverse=True):
    print("Часть, отделяющаяся в ступени", k, "| масса", m, "| сухая", d)