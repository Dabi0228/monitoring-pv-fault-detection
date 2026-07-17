from flask import Flask, request, jsonify
import joblib
import numpy as np

app = Flask(__name__)

model  = joblib.load('/home/chestarannga/rf_pv_model.pkl')
scaler = joblib.load('/home/chestarannga/scaler.pkl')
le     = joblib.load('/home/chestarannga/label_encoder.pkl')

FEATURES = ['suhu panel PV2','suhu panel PV1','suhu konektor -','suhu konektor +',
            'suhu lingkungan','irradiance','voltage','current','power']

@app.route('/predict', methods=['POST'])
def predict():
    data = request.get_json()
    # terima dict bernama, atau list 'features' berisi 9 angka urut
    if 'features' in data:
        x = np.array([data['features']], dtype=float)
    else:
        x = np.array([[float(data[f]) for f in FEATURES]])
    x = scaler.transform(x)
    pred  = model.predict(x)[0]
    proba = float(model.predict_proba(x)[0].max())
    label = le.inverse_transform([pred])[0]
    return jsonify({'label': str(label), 'confidence': round(proba*100, 1)})

if __name__ == '__main__':
    app.run(host='0.0.0.0', port=5000)
