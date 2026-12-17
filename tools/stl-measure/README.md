# Мерење на STL деловите (Python + numpy)

Скрипти со кои се добиени положбите на деловите во `src/robot/robot-config.json`.
```bash
pip install numpy
python holes.py gripper_base.stl z      # кружни отвори/цилиндри по оска (центар, радиус, опсег)
python assemble.py                      # положби на деловите + оски на зглобовите во нулта поза
python gripper.py                       # механизам на грипер: ширина меѓу челустите по агол на рачката
python make_config.py out.json          # генерира конфигурација (иста како src/robot/robot-config.json)
```
Сите мерки и претпоставки се објаснети во `../../CALIBRATION-GUIDE-MK.md`.
