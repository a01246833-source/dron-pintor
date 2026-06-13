from pymavlink import mavutil
import time

device = '/dev/cu.usbmodem1201' 
baud = 115200

print(f"Conectando a {device}...")
master = mavutil.mavlink_connection(device, baud=baud)

master.wait_heartbeat()
print("¡LATIDO RECIBIDO!")

# --- ESTA ES LA PARTE CLAVE ---
# Solicitamos que el Cube envíe TODO el flujo de datos a 10Hz (10 veces por segundo)
master.mav.request_data_stream_send(
    master.target_system, 
    master.target_component,
    mavutil.mavlink.MAV_DATA_STREAM_ALL, 
    10, 1 # 10 Hz, 1 para activar
)
print("Solicitud de datos enviada. Extrayendo altitud...")

try:
    while True:
        # Buscamos el mensaje VFR_HUD (contiene altitud y velocidad)
        msg = master.recv_match(type='VFR_HUD', blocking=True, timeout=1.0)
        
        if msg:
            # alt es la altitud relativa en metros
            print(f"---> ALTITUD ACTUAL: {msg.alt:.2f} metros")
        else:
            # Si sigue sin salir, intentamos forzar la lectura de GLOBAL_POSITION_INT
            msg_gps = master.recv_match(type='GLOBAL_POSITION_INT', blocking=False)
            if msg_gps:
                # relative_alt viene en milímetros, dividimos por 1000
                alt_relativa = msg_gps.relative_alt / 1000.0
                print(f"---> ALTITUD RELATIVA (GPS/Baro): {alt_relativa:.2f} metros")
            else:
                print("Esperando datos... Prueba mover el Cube hacia arriba y abajo.")
            
        time.sleep(0.1)

except KeyboardInterrupt:
    print("Cerrando...")