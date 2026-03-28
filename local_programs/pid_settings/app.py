from flask import Flask, request, jsonify, render_template
from flask_cors import CORS
import webbrowser
import os
import json
import struct
import socket

def envoie_packet (sock, UDP_IP, UDP_PORT, data) : 
    pid_valeurs = struct.pack('<10f', 
                            data["roll"]["kd"], data["roll"]["ki"], data["roll"]["kp"],
                            data["pitch"]["kd"], data["pitch"]["ki"], data["pitch"]["kp"],
                            data["yaw"]["kd"], data["yaw"]["ki"], data["yaw"]["kp"],
                            data["throttle"])
    prefix_packet = b'\xAB\x55'
    packet_pid = prefix_packet + pid_valeurs
    sock.sendto(packet_pid, (UDP_IP, UDP_PORT))


UDP_IP = "192.168.43.13"  # IP de ton ESP32
UDP_PORT = 4210
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)



fichier = "index.html"

chemin = os.path.abspath(fichier)


app = Flask(__name__)
CORS(app)


print("PID actuel :")
# print(data)


@app.route("/")
def index():
    return render_template("index.html")

@app.route("/api/pid", methods=["GET"])
def get_pid():
    try:
        with open("pid_settings.json", "r") as f:
            data = json.load(f)
    except:
        data = {}
    return jsonify(data)

@app.route("/api/pid", methods=["POST"])
def pid():

    data = request.json

    print("PID reçu :")
    print(data)
    
    envoie_packet(sock, UDP_IP, UDP_PORT, data)
    
    # dump json dans un fichier
    with open("pid_settings.json", "w") as f:
        json.dump(data, f, indent=4)

    return jsonify({
        "status": "ok"
    })

webbrowser.open("http://127.0.0.1:5000")

if __name__ == "__main__":
    app.run(debug=True)
