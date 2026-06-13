import cv2
import threading
import time
import math
import numpy as np
import socket  
from pymavlink import mavutil

# --- 1. CONFIGURACIÓN ---
PUERTO_CUBE = '/dev/cu.usbserial-A5069RR4' 
UDP_IP_ESCUCHA = "0.0.0.0"                   
UDP_PORT = 4444                      
ESP32_IP = "192.168.4.1" 

FOV_H_GRADOS = 60.0 
FACTOR_CALIBRACION = 2.8

# Dimensiones de la imagen (globales para acceso desde callbacks)
ancho_img = 1920
alto_img = 1080

# Configuración de Pintura
SEPARACION_LINEAS_METROS = 0.20 # 20 cm entre cada pasada de pintura
DISTANCIA_LLEGADA_NODO = 0.15   # A 15 cm del objetivo, cambia al siguiente

telemetria = {
    "altitud_y": 0.0, "pos_lat_x": 0.0, "pos_forward_norte": 0.0, "distancia_z": 1.0, 
    "pitch": 0.0, "roll": 0.0, "yaw": 0.0, "bateria_v": 0.0
}

# Variables de Estado y Misión
puntos_temp_px = []
ruta_zigzag_actual_px = []
puntos_muro_3d_m = []
ruta_perfecta_m = []
src_pts = None
consecutivos_persona = 0
nodo_actual_idx = 0
estado_sistema = "MAPEANDO" 
bomba_activa = False 

origen_lat = 0.0
origen_alt = 0.0
origen_norte = 0.0
z_objetivo = 1.0
TOLERANCIA_Z_METROS = 0.50 
tiempo_ultimo_comando = 0.0 

sock_envio = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# --- COMUNICACIÓN ACTUADORES ---
def enviar_bomba(potencia):
    global bomba_activa
    estado_actual = (potencia > 0)
    comando = f"B:{int(potencia)}"
    sock_envio.sendto(comando.encode('utf-8'), (ESP32_IP, UDP_PORT))
    
    if estado_actual != bomba_activa:
        print(f"📡 Estado de Bomba: {comando}")
        bomba_activa = estado_actual

def mover_dron_mavlink(master, x_m, y_m, z_m):
    """
    Envía coordenadas al CubePilot para que mueva los motores.
    Usa el sistema NED (North, East, Down).
    """
    try:
        master.mav.set_position_target_local_ned_send(
            0, master.target_system, master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            int(0b110111111000), # Ignora velocidad y aceleración, controla posición X, Y, Z
            x_m, y_m, z_m, # Coordenadas NED
            0, 0, 0, 0, 0, 0, 0, 0)
    except Exception as e:
        print(f"⚠️ Error al enviar comando MAVLink: {e}")

# --- 2. HILOS ---
master_mavlink = None

def hilo_cube():
    global master_mavlink
    try:
        master_mavlink = mavutil.mavlink_connection(PUERTO_CUBE, baud=57600)
        master_mavlink.wait_heartbeat()
        print("✅ Conexión de Telemetría MAVLink establecida")
        
        # Pedimos todas las corrientes de datos (MAV_DATA_STREAM_ALL) para recibir VFR_HUD, SYS_STATUS, etc.
        master_mavlink.mav.request_data_stream_send(
            master_mavlink.target_system, master_mavlink.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
            
        while True:
            msg = master_mavlink.recv_match(type=['VFR_HUD', 'ATTITUDE', 'SYS_STATUS', 'LOCAL_POSITION_NED', 'GLOBAL_POSITION_INT'], blocking=True, timeout=1.0)
            if not msg: continue
            tipo = msg.get_type()
            
            if tipo == 'LOCAL_POSITION_NED':
                telemetria["pos_lat_x"] = msg.y
                telemetria["pos_forward_norte"] = msg.x
                # DESACTIVADO TEMPORALMENTE (ALTITUD INESTABLE EN INTERIORES):
                # telemetria["altitud_y"] = -msg.z
                pass
            elif tipo == 'GLOBAL_POSITION_INT':
                # DESACTIVADO TEMPORALMENTE (ALTITUD INESTABLE EN INTERIORES):
                # telemetria["altitud_y"] = msg.relative_alt / 1000.0
                pass
            elif tipo == 'ATTITUDE':
                telemetria["pitch"] = math.degrees(msg.pitch)
                telemetria["roll"] = math.degrees(msg.roll)
                telemetria["yaw"] = math.degrees(msg.yaw)
                # TRUCO DE LAB: (Borrar si tienes GPS real)
                telemetria["pos_lat_x"] = telemetria["roll"] * 0.05 
            elif tipo == 'SYS_STATUS':
                telemetria["bateria_v"] = msg.voltage_battery / 1000.0 
    except Exception as e: pass

def hilo_esp32_wifi():
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((UDP_IP_ESCUCHA, UDP_PORT))
        print("✅ Receptor Ultrasonido (WiFi UDP) establecido")
        while True:
            data, addr = sock.recvfrom(1024) 
            mensaje = data.decode('utf-8', errors='ignore').strip()
            if mensaje.startswith("D:"):
                try: telemetria["distancia_z"] = float(mensaje.split(":")[1]) / 100.0
                except: pass
    except Exception as e: pass

# --- 3. GEOMETRÍA Y PLANIFICACIÓN DE RUTA ---
def generar_plano_perfecto_y_ruta(puntos_destino_px, m_px, separacion_m=SEPARACION_LINEAS_METROS):
    """
    Genera los puntos de origen del plano (src_pts) y la ruta zigzag en metros (ruta_perfecta_m)
    basándose en los clics en pixeles y en la escala inicial m_px.
    """
    if len(puntos_destino_px) != 4 or m_px == 0:
        return None, [], 0, 0

    p1 = puntos_destino_px[0]
    p2 = puntos_destino_px[1]
    p3 = puntos_destino_px[2]
    p4 = puntos_destino_px[3]

    # Calcular las dimensiones reales del plano en metros usando m_px
    width_m = math.hypot(p2[0] - p1[0], p2[1] - p1[1]) * m_px
    height_m = math.hypot(p4[0] - p1[0], p4[1] - p1[1]) * m_px

    # Crear una cuadrícula de zigzag en el plano perfecto de la pared en metros (origen en 0,0)
    ruta_perfecta_m = []
    y = 0.0
    direccion_der = True
    while y <= height_m:
        if direccion_der:
            ruta_perfecta_m.append((0.0, y))
            ruta_perfecta_m.append((width_m, y))
        else:
            ruta_perfecta_m.append((width_m, y))
            ruta_perfecta_m.append((0.0, y))
        y += separacion_m
        direccion_der = not direccion_der

    # Definir las esquinas correspondientes en la cuadrícula plana (en metros)
    src_pts = np.array([
        [0.0, 0.0],
        [width_m, 0.0],
        [width_m, height_m],
        [0.0, height_m]
    ], dtype=np.float32)

    return src_pts, ruta_perfecta_m, width_m, height_m

def dibujar_geometria_y_medidas(frame, puntos, metros_por_pixel, cx, cy, altitud_y):
    if len(puntos) < 2: return
        
    num_puntos = len(puntos)
    limite = num_puntos if num_puntos == 4 else (num_puntos - 1)
    for i in range(limite):
        p1 = puntos[i]
        p2 = puntos[0] if i == num_puntos - 1 else puntos[i+1]
        cv2.line(frame, p1, p2, (255, 0, 0), 2)
        dist_px = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        dist_m = dist_px * metros_por_pixel
        mid_x, mid_y = int((p1[0] + p2[0])/2), int((p1[1] + p2[1])/2)
        cv2.putText(frame, f"{dist_m:.2f}m", (mid_x, mid_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4) 
        cv2.putText(frame, f"{dist_m:.2f}m", (mid_x, mid_y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

    for i, pt in enumerate(puntos):
        cv2.circle(frame, pt, 6, (0, 0, 255), -1) 
        dx_px = pt[0] - cx; dy_px = cy - pt[1] 
        coord_x = dx_px * metros_por_pixel
        coord_y = altitud_y + (dy_px * metros_por_pixel)
        texto_coord = f"P{i+1}(X:{coord_x:.2f}, Y:{coord_y:.2f})"
        cv2.putText(frame, texto_coord, (pt[0]+10, pt[1]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 4)
        cv2.putText(frame, texto_coord, (pt[0]+10, pt[1]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)

# --- 4. PANEL Y BOTONES (TU DISEÑO EXCELENTE) ---
def dibujar_boton(frame, pt1, pt2, color_bg, color_border, grosor_borde, texto, color_texto):
    cv2.rectangle(frame, pt1, pt2, color_bg, -1)
    if grosor_borde > 0: cv2.rectangle(frame, pt1, pt2, color_border, grosor_borde)
    (w, h), _ = cv2.getTextSize(texto, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
    tx = pt1[0] + (pt2[0] - pt1[0] - w) // 2
    ty = pt1[1] + (pt2[1] - pt1[1] + h) // 2
    cv2.putText(frame, texto, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color_texto, 1, cv2.LINE_AA)

def dibujar_panel_control(frame, metros_por_pixel):
    overlay = frame.copy()
    cv2.rectangle(overlay, (15, 15), (345, 475), (20, 20, 20), -1) 
    cv2.rectangle(overlay, (15, 15), (345, 475), (75, 75, 75), 2)   
    cv2.addWeighted(overlay, 0.75, frame, 0.25, 0, frame)

    z = telemetria["distancia_z"]; y_alt = telemetria["altitud_y"]; x_lat = telemetria["pos_lat_x"]
    pitch = telemetria["pitch"]; roll = telemetria["roll"]; yaw = telemetria["yaw"]; bat = telemetria["bateria_v"]

    cv2.putText(frame, f"SISTEMA: {estado_sistema}", (30, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    
    bomba_col = (50, 255, 50) if bomba_activa else (100, 100, 255)
    cv2.putText(frame, f"BOMBA: {'ENCENDIDA' if bomba_activa else 'APAGADA'}", (30, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.6, bomba_col, 2, cv2.LINE_AA)

    cv2.putText(frame, f"DIST (Z): {z:.2f} m", (30, 105), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 255, 200), 1, cv2.LINE_AA)
    cv2.putText(frame, f"ALTITUD (Y): {y_alt:.2f} m", (30, 135), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 255, 200), 1, cv2.LINE_AA)
    cv2.putText(frame, f"POS (X): {x_lat:.2f} m", (30, 165), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 255, 200), 1, cv2.LINE_AA)
    cv2.putText(frame, f"PITCH: {pitch:.1f}  ROLL: {roll:.1f}", (30, 195), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 180, 255), 1, cv2.LINE_AA)
    cv2.putText(frame, f"YAW: {yaw:.1f}", (30, 220), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 180, 255), 1, cv2.LINE_AA)
    
    bat_col = (0, 0, 255) if (bat < 11.0 and bat > 0) else (200, 255, 200)
    cv2.putText(frame, f"BATERIA: {bat:.1f} V", (30, 250), cv2.FONT_HERSHEY_SIMPLEX, 0.55, bat_col, 1, cv2.LINE_AA)
    cv2.putText(frame, f"ESCALA: 1px = {(metros_por_pixel*100):.2f}cm", (30, 280), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 100), 1, cv2.LINE_AA)

    # Botones
    if estado_sistema == "LISTO":
        dibujar_boton(frame, (30, 310), (330, 350), (0, 140, 255), (0, 180, 255), 1, "PRUEBA (Sin Bomba)", (255, 255, 255))
        dibujar_boton(frame, (30, 365), (330, 405), (20, 20, 180), (40, 40, 220), 1, "INICIAR PINTURA", (255, 255, 255))
    elif estado_sistema == "PRUEBA":
        col = (0, 215, 255) if int(time.time() * 2) % 2 == 0 else (0, 165, 255)
        dibujar_boton(frame, (30, 310), (330, 350), col, (255, 255, 255), 2, "PRUEBA ACTIVA", (0, 0, 0))
        dibujar_boton(frame, (30, 365), (330, 405), (45, 45, 45), (70, 70, 70), 1, "INICIAR PINTURA", (120, 120, 120))
    elif estado_sistema == "PINTANDO":
        dibujar_boton(frame, (30, 310), (330, 350), (45, 45, 45), (70, 70, 70), 1, "PRUEBA", (120, 120, 120))
        col = (50, 50, 255) if int(time.time() * 2) % 2 == 0 else (0, 0, 200)
        dibujar_boton(frame, (30, 365), (330, 405), col, (255, 255, 255), 2, "PINTANDO...", (255, 255, 255))

    if estado_sistema in ["LISTO", "PRUEBA", "PINTANDO"]:
        bg = (0, 0, 180) if bomba_activa else (15, 15, 15)
        tc = (255, 255, 255) if bomba_activa else (100, 100, 255)
        dibujar_boton(frame, (30, 420), (330, 460), bg, (0, 0, 255), 2, "APAGAR BOMBA", tc)

def mapear_clic(event, x, y, flags, param):
    global puntos_temp_px, ruta_zigzag_actual_px, estado_sistema, origen_lat, origen_alt, origen_norte, z_objetivo, nodo_actual_idx, ancho_img, alto_img
    global puntos_muro_3d_m, src_pts, ruta_perfecta_m
    
    if event == cv2.EVENT_LBUTTONDOWN:
        if 15 <= x <= 345 and 15 <= y <= 475:
            if 30 <= x <= 330:
                if estado_sistema in ["LISTO", "PRUEBA", "PINTANDO"]:
                    if 310 <= y <= 350 and estado_sistema == "LISTO":
                        estado_sistema = "PRUEBA"
                        origen_lat = telemetria["pos_lat_x"]
                        origen_alt = telemetria["altitud_y"]
                        origen_norte = telemetria["pos_forward_norte"]
                        z_objetivo = telemetria["distancia_z"]
                        nodo_actual_idx = 0
                        enviar_bomba(0)
                    elif 365 <= y <= 405 and estado_sistema == "LISTO":
                        estado_sistema = "PINTANDO"
                        origen_lat = telemetria["pos_lat_x"]
                        origen_alt = telemetria["altitud_y"]
                        origen_norte = telemetria["pos_forward_norte"]
                        z_objetivo = telemetria["distancia_z"]
                        nodo_actual_idx = 0
                    elif 420 <= y <= 460:
                        estado_sistema = "LISTO"
                        enviar_bomba(0)
            return

        if estado_sistema == "MAPEANDO":
            puntos_temp_px.append((x, y))
            if len(puntos_temp_px) == 4:
                # Extraer telemetría actual del dron
                z = telemetria["distancia_z"]
                origen_lat = telemetria["pos_lat_x"]
                origen_alt = telemetria["altitud_y"]
                origen_norte = telemetria["pos_forward_norte"]
                
                # Calcular factor de escala (m_px)
                fov_rad = math.radians(FOV_H_GRADOS)
                ancho_muro = 2 * z * math.tan(fov_rad / 2)
                m_px_origen = (ancho_muro / ancho_img) * FACTOR_CALIBRACION if ancho_img > 0 else 0
                
                # Convertir los 4 clics 2D a coordenadas 3D (en metros)
                puntos_muro_3d_m = []
                cx = ancho_img // 2
                cy = alto_img // 2
                for pt in puntos_temp_px:
                    mx = origen_lat + (pt[0] - cx) * m_px_origen
                    my = origen_alt + (cy - pt[1]) * m_px_origen
                    puntos_muro_3d_m.append((mx, my))
                
                # Generar el plano perfecto y la ruta en metros
                src_pts, ruta_perfecta_m, _, _ = generar_plano_perfecto_y_ruta(puntos_temp_px, m_px_origen, SEPARACION_LINEAS_METROS)
                
                # Calcular la ruta inicial proyectada para mostrarla inmediatamente
                if src_pts is not None and len(ruta_perfecta_m) > 0:
                    dst_pts = np.array(puntos_temp_px, dtype=np.float32)
                    M = cv2.getPerspectiveTransform(src_pts, dst_pts)
                    pts_arr = np.array(ruta_perfecta_m, dtype=np.float32).reshape(-1, 1, 2)
                    pts_proyectados = cv2.perspectiveTransform(pts_arr, M)
                    ruta_zigzag_actual_px = []
                    for pt in pts_proyectados:
                        ruta_zigzag_actual_px.append((int(pt[0][0]), int(pt[0][1])))
                
                z_objetivo = z
                estado_sistema = "LISTO"

# --- 5. BUCLE PRINCIPAL ---
threading.Thread(target=hilo_cube, daemon=True).start()
threading.Thread(target=hilo_esp32_wifi, daemon=True).start()

cap = cv2.VideoCapture(2) 
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)

cv2.namedWindow("Panel de Control - Dron Pintor")
cv2.setMouseCallback("Panel de Control - Dron Pintor", mapear_clic)

# Cargar modelo DNN MobileNetSSD para detección de personas
net = cv2.dnn.readNetFromCaffe("MobileNetSSD_deploy.prototxt", "MobileNetSSD_deploy.caffemodel")

while True:
    ret, frame = cap.read()
    if not ret: break

    alto_img, ancho_img, _ = frame.shape
    z, y_alt, x_lat = telemetria["distancia_z"], telemetria["altitud_y"], telemetria["pos_lat_x"]
    
    fov_rad = math.radians(FOV_H_GRADOS)
    ancho_muro = 2 * z * math.tan(fov_rad / 2)
    m_px = (ancho_muro / ancho_img) * FACTOR_CALIBRACION if ancho_img > 0 else 0
    cx_pantalla, cy_pantalla = ancho_img // 2, alto_img // 2

    puntos_proyectados_px = []

    # --- DETECCION DE PERSONAS CON RED NEURONAL (DNN) ---
    persona_detectada = False
    
    # Preprocesamiento para MobileNetSSD: 300x300, factor de escala 0.007843, media restada 127.5
    blob = cv2.dnn.blobFromImage(cv2.resize(frame, (300, 300)), 0.007843, (300, 300), 127.5)
    net.setInput(blob)
    detecciones = net.forward()
    
    detecciones_validas = []
    
    # El output de MobileNetSSD tiene forma (1, 1, N, 7)
    for i in range(detecciones.shape[2]):
        confianza = detecciones[0, 0, i, 2]
        
        # Filtro de confianza mínimo alto (60%) para evitar detecciones dudosas
        if confianza > 0.60:
            class_id = int(detecciones[0, 0, i, 1])
            
            # Clase 15 es 'person' (persona) en el dataset PASCAL VOC en el que está entrenado MobileNetSSD
            if class_id == 15:
                # Obtener coordenadas relativas y escalarlas al tamaño de la pantalla
                box = detecciones[0, 0, i, 3:7] * np.array([ancho_img, alto_img, ancho_img, alto_img])
                (x_orig, y_orig, x_fin, y_fin) = box.astype("int")
                
                # Asegurar que las cajas queden dentro de los límites de la pantalla
                x_orig = max(0, x_orig)
                y_orig = max(0, y_orig)
                x_fin = min(ancho_img, x_fin)
                y_fin = min(alto_img, y_fin)
                
                w_orig = x_fin - x_orig
                h_orig = y_fin - y_orig
                
                detecciones_validas.append((x_orig, y_orig, w_orig, h_orig, confianza))
                
    # Conteo de consistencia temporal (para mayor estabilidad de la alerta de seguridad)
    if len(detecciones_validas) > 0:
        consecutivos_persona = min(consecutivos_persona + 1, 3)
    else:
        consecutivos_persona = max(consecutivos_persona - 1, 0)
        
    # Activamos la alerta de seguridad si tenemos al menos 2 frames consecutivos con detección
    if consecutivos_persona >= 2:
        persona_detectada = True
        
    # Dibujar las personas válidas
    for (x_orig, y_orig, w_orig, h_orig, confianza) in detecciones_validas:
        # Dibujamos caja de advertencia en rojo
        cv2.rectangle(frame, (x_orig, y_orig), (x_orig + w_orig, y_orig + h_orig), (0, 0, 255), 3)
        # Dibujamos la confianza
        cv2.putText(frame, f"PERSONA DETECTADA ({confianza*100:.1f}%)", (x_orig, y_orig - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

    # --- DIBUJO Y LÓGICA DE NAVEGACIÓN ---
    if estado_sistema == "MAPEANDO":
        # Usar los clics temporales en 2D durante el mapeo
        for pt in puntos_temp_px: cv2.circle(frame, pt, 5, (0, 0, 255), -1)
        dibujar_geometria_y_medidas(frame, puntos_temp_px, m_px, cx_pantalla, cy_pantalla, y_alt)
            
    elif estado_sistema in ["LISTO", "PRUEBA", "PINTANDO"]:
        # Proyectar dinámicamente los puntos 3D a la pantalla usando la telemetría actual
        if len(puntos_muro_3d_m) == 4:
            for pt in puntos_muro_3d_m:
                mx, my = pt
                px_x = int(cx_pantalla + (mx - x_lat) / m_px) if m_px > 0 else cx_pantalla
                px_y = int(cy_pantalla - (my - y_alt) / m_px) if m_px > 0 else cy_pantalla
                puntos_proyectados_px.append((px_x, px_y))

            # Recalcular homografía M en tiempo real y proyectar la ruta zigzag en cada frame
            if src_pts is not None and len(ruta_perfecta_m) > 0:
                dst_pts = np.array(puntos_proyectados_px, dtype=np.float32)
                M = cv2.getPerspectiveTransform(src_pts, dst_pts)
                pts_arr = np.array(ruta_perfecta_m, dtype=np.float32).reshape(-1, 1, 2)
                pts_proyectados = cv2.perspectiveTransform(pts_arr, M)
                ruta_zigzag_actual_px = []
                for pt in pts_proyectados:
                    ruta_zigzag_actual_px.append((int(pt[0][0]), int(pt[0][1])))

        # Dibujar el contorno proyectado en azul
        if len(puntos_proyectados_px) == 4:
            pts_arr = np.array(puntos_proyectados_px, dtype=np.int32)
            cv2.polylines(frame, [pts_arr], isClosed=True, color=(255, 0, 0), thickness=2)
            
        dibujar_geometria_y_medidas(frame, puntos_proyectados_px, m_px, cx_pantalla, cy_pantalla, y_alt)
        
        # Dibujar la ruta zigzag con estética HUD premium (glowing neon, progreso de nodos y partículas de flujo)
        if len(ruta_zigzag_actual_px) > 1:
            for i in range(len(ruta_zigzag_actual_px)-1):
                p1 = ruta_zigzag_actual_px[i]
                p2 = ruta_zigzag_actual_px[i+1]
                
                # Determinar si el segmento ya fue recorrido
                if i < nodo_actual_idx:
                    # Segmento completado (Verde neon atenuado)
                    cv2.line(frame, p1, p2, (80, 150, 80), 3, lineType=cv2.LINE_AA)
                    cv2.line(frame, p1, p2, (180, 220, 180), 1, lineType=cv2.LINE_AA)
                else:
                    # Segmento futuro (Neon Cian / Azul brillante)
                    cv2.line(frame, p1, p2, (255, 180, 0), 4, lineType=cv2.LINE_AA) # Glow
                    cv2.line(frame, p1, p2, (255, 255, 200), 1, lineType=cv2.LINE_AA) # Core
                    
                    # Dibujar nodo intermedio
                    cv2.circle(frame, p2, 4, (255, 180, 0), -1, lineType=cv2.LINE_AA)
                    cv2.circle(frame, p2, 2, (255, 255, 200), -1, lineType=cv2.LINE_AA)
                    
                    # Partícula animada fluyendo a lo largo del segmento para indicar dirección de avance
                    t_flow = (time.time() * 0.8 + i * 0.25) % 1.0
                    fx = int((1 - t_flow) * p1[0] + t_flow * p2[0])
                    fy = int((1 - t_flow) * p1[1] + t_flow * p2[1])
                    cv2.circle(frame, (fx, fy), 3, (255, 255, 255), -1, lineType=cv2.LINE_AA)

        if estado_sistema in ["PRUEBA", "PINTANDO"] and m_px > 0 and len(puntos_proyectados_px) == 4:
            dron_px_x = cx_pantalla
            dron_px_y = cy_pantalla
            punto_dron = (dron_px_x, dron_px_y)
            
            # --- EVALUACIÓN Y SEGUIMIENTO DE WAYPOINTS (NODOS) ---
            if nodo_actual_idx < len(ruta_zigzag_actual_px):
                nodo_objetivo = ruta_zigzag_actual_px[nodo_actual_idx]
                
                # Dibujar un anillo parpadeante y pulsante tipo HUD sobre el objetivo actual
                pulsacion = int(6 * math.sin(time.time() * 12))
                radio_externo = 18 + pulsacion
                cv2.circle(frame, nodo_objetivo, radio_externo, (255, 0, 255), 2, lineType=cv2.LINE_AA)
                cv2.circle(frame, nodo_objetivo, 5, (255, 255, 255), -1, lineType=cv2.LINE_AA)
                cv2.circle(frame, nodo_objetivo, 8, (255, 0, 255), 1, lineType=cv2.LINE_AA)
                
                # Si el dron físico se acerca a menos de X cm del objetivo en la pantalla
                distancia_al_nodo_px = math.hypot(dron_px_x - nodo_objetivo[0], dron_px_y - nodo_objetivo[1])
                distancia_al_nodo_m = distancia_al_nodo_px * m_px
                
                if distancia_al_nodo_m < DISTANCIA_LLEGADA_NODO:
                    nodo_actual_idx += 1 # ¡Llegó! Pasamos al siguiente
                    print(f"🎯 Waypoint {nodo_actual_idx} alcanzado.")
                else:
                    # Enviar comando de movimiento al CubePilot en modo GUIDED a 10 Hz para evitar lag por saturación
                    ahora = time.time()
                    if ahora - tiempo_ultimo_comando > 0.10:
                        # Calcular posición física objetivo en metros
                        delta_x_px = nodo_objetivo[0] - cx_pantalla
                        delta_y_px = cy_pantalla - nodo_objetivo[1]
                        
                        objetivo_lat_m = x_lat + (delta_x_px * m_px)
                        objetivo_alt_m = y_alt + (delta_y_px * m_px)
                        
                        # x_m (Norte) = origen_norte (mantiene la distancia a la pared)
                        # y_m (Este)  = objetivo_lat_m (movimiento horizontal)
                        # z_m (Down)  = -objetivo_alt_m (movimiento vertical, invertido por sistema NED)
                        if master_mavlink is not None:
                            mover_dron_mavlink(master_mavlink, origen_norte, objetivo_lat_m, -objetivo_alt_m)
                        tiempo_ultimo_comando = ahora
            else:
                cv2.putText(frame, "¡MISION COMPLETADA!", (cx_pantalla-150, 100), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 3)
                if bomba_activa: enviar_bomba(0)

            # --- SEGURIDAD Y BOMBA ---
            # Evaluamos si el centro de la cámara (el dron físico) está dentro de puntos_proyectados_px
            punto_dron_centro = (cx_pantalla, cy_pantalla)
            contorno = np.array(puntos_proyectados_px, dtype=np.int32)
            adentro_muro = cv2.pointPolygonTest(contorno, punto_dron_centro, False) >= 0
            distancia_ok = abs(z - z_objetivo) <= TOLERANCIA_Z_METROS

            # Definir color del indicador central (Verde si es seguro y no hay personas, Rojo si no)
            color_foco = (0, 255, 0) if (adentro_muro and distancia_ok and not persona_detectada) else (0, 0, 255)
            
            # Dibujar el indicador del dron en el centro físico de la pantalla
            cv2.circle(frame, punto_dron_centro, 15, (255, 255, 255), 2)
            cv2.circle(frame, punto_dron_centro, 10, color_foco, -1)

            if estado_sistema == "PRUEBA":
                enviar_bomba(0)
            elif estado_sistema == "PINTANDO":
                if adentro_muro and distancia_ok and not persona_detectada and (nodo_actual_idx < len(ruta_zigzag_actual_px)):
                    enviar_bomba(255)
                else:
                    enviar_bomba(0)

    # --- ALERTA VISUAL DE SEGURIDAD ---
    if persona_detectada:
        if int(time.time() * 2) % 2 == 0:
            overlay = frame.copy()
            cv2.rectangle(overlay, (cx_pantalla - 400, 50), (cx_pantalla + 400, 110), (0, 0, 255), -1)
            cv2.addWeighted(overlay, 0.7, frame, 0.3, 0, frame)
            cv2.putText(frame, "!!! DETECCION DE PERSONAS - BOMBA BLOQUEADA !!!", 
                        (cx_pantalla - 380, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)

    dibujar_panel_control(frame, m_px)
    cv2.imshow("Panel de Control - Dron Pintor", frame)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        enviar_bomba(0); break
    elif key == ord('c'):
        puntos_temp_px = []
        ruta_zigzag_actual_px = []
        puntos_muro_3d_m = []
        ruta_perfecta_m = []
        src_pts = None
        consecutivos_persona = 0
        estado_sistema = "MAPEANDO"
        enviar_bomba(0)

cap.release()
cv2.destroyAllWindows()