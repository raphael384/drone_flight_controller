from flask import Flask, request, jsonify
from flask_cors import CORS
import webbrowser
import os

fichier = "index.html"

chemin = os.path.abspath(fichier)

webbrowser.open("file://" + chemin)

app = Flask(__name__)
CORS(app)

@app.route("/api/pid", methods=["POST"])
def pid():

    data = request.json

    print("PID reçu :")
    print(data)

    # Exemple accès
    roll_kp = data["roll"]["kp"]
    throttle = data["throttle"]
    
    print(type(roll_kp))

    return jsonify({
        "status": "ok"
    })


if __name__ == "__main__":
    app.run(debug=True)
