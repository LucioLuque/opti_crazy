"""Markers de RViz que usan varios nodos."""
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

COLORES_DRONES = [(0.1, 0.8, 0.9), (0.9, 0.2, 0.8), (0.95, 0.85, 0.1)]


def color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def punto(v):
    return Point(x=float(v[0]), y=float(v[1]), z=float(v[2]))


def marker(frame, stamp, ns, tipo, idx=0):
    m = Marker()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.ns, m.id, m.type, m.action = ns, idx, tipo, Marker.ADD
    m.pose.orientation.w = 1.0
    return m


def texto(frame, stamp, ns, posicion, contenido, rgb, alto=0.09):
    t = marker(frame, stamp, ns, Marker.TEXT_VIEW_FACING)
    t.pose.position = punto(posicion)
    t.scale.z = alto
    t.color = color(*rgb)
    t.text = contenido
    return t


def recorridos(frame, stamp, drones, origen, plan):
    """Una línea por dron con el recorrido planeado (o DELETE si no hay plan)."""
    ms = []
    for i, d in enumerate(drones):
        linea = marker(frame, stamp, 'plan_recorrido', Marker.LINE_STRIP, i)
        puntos = marker(frame, stamp, 'plan_puntos', Marker.SPHERE_LIST, i)
        if plan is None or d not in origen:
            linea.action = puntos.action = Marker.DELETE
            ms += [linea, puntos]
            continue
        camino = [origen[d]] + [paso.objetivos[d] for paso in plan.pasos]
        r, g, b = COLORES_DRONES[i % len(COLORES_DRONES)]
        linea.scale.x = 0.012
        linea.color = color(r, g, b, 0.9)
        linea.points = [punto(v) for v in camino]
        puntos.scale.x = puntos.scale.y = puntos.scale.z = 0.035
        puntos.color = color(r, g, b, 0.9)
        puntos.points = [punto(v) for v in camino[1:-1]]
        ms += [linea, puntos]
    return ms
