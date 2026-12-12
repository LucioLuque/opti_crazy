"""Markers de RViz que usan viz y el mission_manager."""
import unicodedata
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from hoop_mission.planner import sweep

# Un color por dron (cf1, cf2, cf3), el mismo en su nombre y en su recorrido planeado.
DRONE_COLORS = [(0.1, 0.8, 0.9), (0.9, 0.2, 0.8), (0.95, 0.85, 0.1)]


def color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def point(v):
    return Point(x=float(v[0]), y=float(v[1]), z=float(v[2]))


def marker(frame, stamp, ns, kind, idx=0):
    """Un Marker vacío del tipo `kind`, identificado por (ns, idx)."""
    m = Marker()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.ns, m.id, m.type, m.action = ns, idx, kind, Marker.ADD
    m.pose.orientation.w = 1.0
    return m


def text_marker(frame, stamp, ns, position, content, rgb, height=0.09):
    """Texto que siempre mira a la cámara."""
    t = marker(frame, stamp, ns, Marker.TEXT_VIEW_FACING)
    t.pose.position = point(position)
    t.scale.z = height
    # Ancho del espacio entre palabras. Si no se da, RViz (Humble) lo calcula para letras de
    # 1 m de alto y no lo corrige con el tamaño real: las palabras salen muy separadas.
    t.scale.x = 0.4 * height
    t.color = color(*rgb)
    # RViz no dibuja letras con acento ("misión" sale "misi n"): se escriben sin acento.
    t.text = unicodedata.normalize('NFKD', content).encode('ascii', 'ignore').decode()
    return t


def coordinates(v):
    """'(x, y, z)' en metros, con 2 decimales."""
    return '(' + ', '.join(f'{float(c):.2f}' for c in v[:3]) + ')'


def planned_paths(frame, stamp, drones, origins, plan):
    """Una línea por dron con el recorrido planeado, con un punto en cada destino (o DELETE si
    no hay plan). La usa el mission_manager, que es el que tiene el plan."""
    markers = []
    for i, d in enumerate(drones):
        line = marker(frame, stamp, 'plan_recorrido', Marker.LINE_STRIP, i)
        dots = marker(frame, stamp, 'plan_puntos', Marker.SPHERE_LIST, i)
        if plan is None or d not in origins:
            line.action = dots.action = Marker.DELETE
            markers += [line, dots]
            continue
        # Los pasos en que la formación gira son curvas: se dibujan con puntos intermedios.
        path, stops, position = [origins[d]], [], {k: v for k, v in origins.items()}
        for step in plan.steps:
            if abs(step.rotation) > 1e-9 and all(k in position for k in step.targets):
                curve = sweep(position, step.targets, step.rotation, samples=25)
                path += list(curve[1:, list(step.targets).index(d)])
            else:
                path.append(step.targets[d])
            stops.append(step.targets[d])
            position = dict(step.targets)
        r, g, b = DRONE_COLORS[i % len(DRONE_COLORS)]
        line.scale.x = 0.012
        line.color = color(r, g, b, 0.9)
        line.points = [point(v) for v in path]
        dots.scale.x = dots.scale.y = dots.scale.z = 0.035
        dots.color = color(r, g, b, 0.9)
        dots.points = [point(v) for v in stops[:-1]]
        markers += [line, dots]
    return markers
