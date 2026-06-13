import socket

# Configuración para escuchar datos UDP
UDP_IP = "0.0.0.0" # Escucha en todas las interfaces de red
UDP_PORT = 4444

print("Iniciando receptor WiFi (UDP)...")

try:
    # Crear el "enchufe" virtual para recibir los datos
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    
    print("¡Listo! Escuchando distancias del dron...\n" + "-"*40)
    
    while True:
        # Esperar a que llegue un paquete por el aire
        data, addr = sock.recvfrom(1024) # buffer de 1024 bytes
        mensaje = data.decode('utf-8').strip()
        
        if mensaje.startswith("D:"):
            distancia = float(mensaje.split(":")[1])
            print(f"📡 Distancia recibida: {distancia:.2f} cm")

except KeyboardInterrupt:
    print("\nDetenido por el usuario.")
finally:
    sock.close()