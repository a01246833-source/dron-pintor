import cv2
import json
import time
import numpy as np
from pathlib import Path

VENTANA = "Dron Pintor - Prueba con Webcam"
MIN_PUNTOS = 4

puntos = []
poligono_cerrado = False
ruta_zigzag = []
ultima_mascara = None
mirror = False


def nada(x):
    pass


def reiniciar():
    global puntos, poligono_cerrado, ruta_zigzag, ultima_mascara
    puntos = []
    poligono_cerrado = False
    ruta_zigzag = []
    ultima_mascara = None


def guardar_mision(frame_shape, paso_px):
    if len(puntos) < MIN_PUNTOS:
        print("[WARN] No hay suficientes puntos para guardar.")
        return

    data = {
        "timestamp": time.strftime("%Y-%m-%d_%H-%M-%S"),
        "frame_width": int(frame_shape[1]),
        "frame_height": int(frame_shape[0]),
        "puntos_poligono_px": [(int(x), int(y)) for x, y in puntos],
        "ruta_zigzag_px": [(int(x), int(y)) for x, y in ruta_zigzag],
        "paso_zigzag_px": int(paso_px),
        "min_puntos": MIN_PUNTOS
    }

    out_dir = Path("misiones_dron")
    out_dir.mkdir(exist_ok=True)

    nombre = time.strftime("mision_webcam_%Y%m%d_%H%M%S.json")
    ruta = out_dir / nombre

    with open(ruta, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=4, ensure_ascii=False)

    print(f"[OK] Misión guardada en: {ruta}")


def generar_ruta_zigzag(shape, poligono, paso_px):
    h, w = shape[:2]
    mask = np.zeros((h, w), dtype=np.uint8)

    poly = np.array(poligono, dtype=np.int32)
    cv2.fillPoly(mask, [poly], 255)

    ymin = max(0, int(np.min(poly[:, 1])))
    ymax = min(h - 1, int(np.max(poly[:, 1])))

    paso_px = max(2, int(paso_px))
    path = []
    izquierda_a_derecha = True

    for y in range(ymin, ymax + 1, paso_px):
        xs = np.flatnonzero(mask[y] > 0)

        if xs.size < 2:
            continue

        cortes = np.where(np.diff(xs) > 1)[0]
        starts = np.r_[0, cortes + 1]
        ends = np.r_[cortes, xs.size - 1]

        segmentos = [(int(xs[s]), int(xs[e])) for s, e in zip(starts, ends)]

        if izquierda_a_derecha:
            for x1, x2 in segmentos:
                path.append((x1, y))
                path.append((x2, y))
        else:
            for x1, x2 in segmentos[::-1]:
                path.append((x2, y))
                path.append((x1, y))

        izquierda_a_derecha = not izquierda_a_derecha

    ruta_limpia = []
    for p in path:
        if not ruta_limpia or p != ruta_limpia[-1]:
            ruta_limpia.append(p)

    return ruta_limpia, mask


def dibujar_texto_multilinea(img, lineas, x=10, y=25, dy=24, color=(255, 255, 255)):
    for i, linea in enumerate(lineas):
        cv2.putText(
            img, linea, (x, y + i * dy),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2, cv2.LINE_AA
        )


def mouse_callback(event, x, y, flags, param):
    global puntos, poligono_cerrado, ruta_zigzag

    if event == cv2.EVENT_LBUTTONDOWN and not poligono_cerrado:
        puntos.append((x, y))
        ruta_zigzag = []

    elif event == cv2.EVENT_RBUTTONDOWN and not poligono_cerrado and len(puntos) > 0:
        puntos.pop()
        ruta_zigzag = []


def abrir_webcam():
    # Prueba varios índices comunes de webcam
    indices = [0, 1, 2, 3]

    for idx in indices:
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            cap.set(cv2.CAP_PROP_FPS, 30)

            ok, _ = cap.read()
            if ok:
                print(f"[OK] Webcam abierta en índice {idx}")
                return cap, idx
            cap.release()

    return None, None


def main():
    global poligono_cerrado, ruta_zigzag, ultima_mascara, mirror

    cap, cam_index = abrir_webcam()

    if cap is None:
        print("[ERROR] No se pudo abrir la webcam.")
        print("Revisa permisos de cámara o prueba otro índice.")
        return

    cv2.namedWindow(VENTANA, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(VENTANA, 1280, 720)
    cv2.setMouseCallback(VENTANA, mouse_callback)
    cv2.createTrackbar("Paso zigzag (px)", VENTANA, 30, 200, nada)
    cv2.createTrackbar("Opacidad area", VENTANA, 40, 100, nada)

    while True:
        ok, frame = cap.read()
        if not ok:
            print("[WARN] No llegó frame de la webcam.")
            break

        if mirror:
            frame = cv2.flip(frame, 1)

        frame_vis = frame.copy()
        paso_px = cv2.getTrackbarPos("Paso zigzag (px)", VENTANA)
        alpha = cv2.getTrackbarPos("Opacidad area", VENTANA) / 100.0
        paso_px = max(2, paso_px)

        if len(puntos) > 0:
            for i, (x, y) in enumerate(puntos):
                cv2.circle(frame_vis, (x, y), 6, (0, 165, 255), -1)
                cv2.putText(
                    frame_vis, f"{i+1}", (x + 8, y - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2, cv2.LINE_AA
                )

            for i in range(len(puntos) - 1):
                cv2.line(frame_vis, puntos[i], puntos[i + 1], (255, 255, 0), 2)

            if poligono_cerrado and len(puntos) >= MIN_PUNTOS:
                cv2.line(frame_vis, puntos[-1], puntos[0], (255, 255, 0), 2)

                overlay = frame_vis.copy()
                poly = np.array(puntos, dtype=np.int32)
                cv2.fillPoly(overlay, [poly], (0, 80, 255))
                frame_vis = cv2.addWeighted(overlay, alpha, frame_vis, 1 - alpha, 0)

        if len(ruta_zigzag) >= 2:
            for i in range(len(ruta_zigzag) - 1):
                cv2.line(frame_vis, ruta_zigzag[i], ruta_zigzag[i + 1], (0, 255, 0), 2)
            for p in ruta_zigzag:
                cv2.circle(frame_vis, p, 2, (0, 255, 0), -1)

        estado = "ABIERTO"
        if poligono_cerrado:
            estado = "CERRADO"

        lineas = [
            f"Camara: webcam indice {cam_index}",
            "Controles:",
            "Click izquierdo: agregar punto",
            "Click derecho: eliminar ultimo punto",
            "C: cerrar poligono",
            "Z: generar zig-zag",
            "S: guardar mision",
            "R: reiniciar",
            "M: espejo ON/OFF",
            "Q o ESC: salir",
            "",
            f"Puntos: {len(puntos)}",
            f"Estado: {estado}",
            f"Paso zig-zag: {paso_px}px",
            f"Espejo: {'ON' if mirror else 'OFF'}"
        ]
        dibujar_texto_multilinea(frame_vis, lineas)

        cv2.imshow(VENTANA, frame_vis)
        key = cv2.waitKey(1) & 0xFF

        if key in [27, ord('q')]:
            break

        elif key == ord('r'):
            reiniciar()

        elif key == ord('m'):
            mirror = not mirror

        elif key == ord('c'):
            if len(puntos) >= MIN_PUNTOS:
                poligono_cerrado = True
                print("[OK] Polígono cerrado.")
            else:
                print(f"[WARN] Necesitas al menos {MIN_PUNTOS} puntos.")

        elif key == ord('z'):
            if poligono_cerrado and len(puntos) >= MIN_PUNTOS:
                ruta_zigzag, ultima_mascara = generar_ruta_zigzag(frame.shape, puntos, paso_px)
                print(f"[OK] Ruta zig-zag generada con {len(ruta_zigzag)} puntos.")
            else:
                print("[WARN] Primero cierra el polígono con al menos 4 puntos.")

        elif key == ord('s'):
            guardar_mision(frame.shape, paso_px)

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
