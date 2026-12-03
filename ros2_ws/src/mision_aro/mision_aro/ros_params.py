"""Parámetros del planificador como parámetros de ROS.

Cada campo de `Parametros` se declara en el nodo con el mismo nombre y el mismo valor por
defecto, así se cambian desde el yaml o con `ros2 param set` sin tocar código.
"""
from dataclasses import fields

from mision_aro.planificador import Parametros


def declarar(nodo):
    por_defecto = Parametros()
    for f in fields(Parametros):
        valor = getattr(por_defecto, f.name)
        if isinstance(valor, tuple):
            valor = [float(x) for x in valor]
        nodo.declare_parameter(f.name, valor)


def leer(nodo):
    valores = {}
    for f in fields(Parametros):
        v = nodo.get_parameter(f.name).value
        if isinstance(getattr(Parametros, f.name, None), tuple) or isinstance(v, list):
            v = tuple(float(x) for x in v)
        valores[f.name] = v
    return Parametros(**valores)
