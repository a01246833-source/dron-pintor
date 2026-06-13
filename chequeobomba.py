import serial
import time

# Configuración del puerto detectado en tu imagen
puerto_mac = '/dev/cu.usbserial-0001' 
baudios = 115200

try:
    # Establecemos la comunicación serial
    esp32 = serial.Serial(puerto_mac, baudios, timeout=1)
    time.sleep(2) # Pausa necesaria para que el ESP32 reinicie la conexión
    print(f"--- Conexión exitosa en: {puerto_mac} ---")
except Exception as e:
    print(f"Error de conexión: {e}")
    exit()

def enviar_presion(valor):
    """Envía el valor PWM (0-255) al ESP32"""
    esp32.write(f"{valor}\n".encode())
    print(f">> Enviado al ESP32: {valor}")

# Bucle de interacción para pruebas de visión
while True:
    print("\n--- CONTROL DE PRESIÓN: DRON PINTOR ---")
    respuesta = input("¿Listo para pintar? (si / no / stop): ").lower()

    if respuesta == 'si':
        try:
            # 255 es potencia máxima para lejos, 120-150 para cerca
            presion = int(input("Ingresa nivel de presión PWM (0 a 255): "))
            if 0 <= presion <= 255:
                enviar_presion(presion)
            else:
                print("Valor fuera de rango (0-255).")
        except ValueError:
            print("Por favor, ingresa un número válido.")
            
    elif respuesta == 'no' or respuesta == 'stop':
        enviar_presion(0) # Apaga la bomba por seguridad
        print("Bomba desactivada.")
        if respuesta == 'stop':
            break
    else:
        print("Comando no reconocido.")

esp32.close()
print("Sistema cerrado.")