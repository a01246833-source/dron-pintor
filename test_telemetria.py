from pymavlink import mavutil
import time

PUERTO = '/dev/tty.usbserial-A5069RR4' 
BAUD = 57600

print(f"Abriendo enlace en {PUERTO}...")
try:
    master = mavutil.mavlink_connection(PUERTO, baud=BAUD)
    
    print("Esperando el Heartbeat del Cube Orange+...")
    master.wait_heartbeat()
    print("¡CONEXIÓN EXITOSA! Cube detectado en el aire.")
    
    # --- LA LLAVE MAESTRA: Pedirle al Cube que envíe los datos de los sensores ---
    # Parámetros: (ID_Sistema, ID_Componente, ID_Stream, Tasa_en_Hz, Activar/Desactivar)
    # MAV_DATA_STREAM_ALL (0) le pide todos los datos disponibles a 4 Hz (4 veces por segundo)
    master.mav.request_data_stream_send(
        master.target_system, 
        master.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, 
        4, 
        1
    )
    print("Solicitud de flujo de datos enviada al Cube. Escuchando orientación...")
    
    while True:
        # Buscamos el mensaje ATTITUDE en el aire
        msg = master.recv_match(type='ATTITUDE', blocking=True, timeout=1)
        if msg:
            # Convertimos de radianes a grados para que sea legible para ti
            roll_deg = msg.roll * (180 / 3.141592)
            pitch_deg = msg.pitch * (180 / 3.141592)
            yaw_deg = msg.yaw * (180 / 3.141592)
            
            print(f"[Tarot X8] Roll: {roll_deg:.1f}° | Pitch: {pitch_deg:.1f}° | Yaw: {yaw_deg:.1f}°")
        else:
            print("Esperando paquete ATTITUDE...")
            
        time.sleep(0.1)

except Exception as e:
    print(f"Error en la comunicación: {e}")