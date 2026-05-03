import json
import boto3
from decimal import Decimal
from datetime import datetime, timezone
import json
import urllib3

http = urllib3.PoolManager()
dynamodb = boto3.resource('dynamodb')
table = dynamodb.Table('vacuum_blower_ml_dataset')

# ---------- Utility Functions ----------

def moving_average(values):
    return sum(values) / len(values)

def calculate_trust(a, b):

    diff = abs(a - b)

    if max(a, b) == 0:
        return 1

    trust = 1 - (diff / max(a, b))
    return max(0, trust)

def handle_missing(values):

    cleaned = []

    for v in values:
        if v is None:
            cleaned.append(0)
        else:
            cleaned.append(v)

    return cleaned


# ---------- Feature Extraction ----------

def extract_fan_features(sensor):

    tempA = sensor["temp_A"]
    tempB = sensor["temp_B"]

    vibA = sensor["vibration_A"]
    vibB = sensor["vibration_B"]

    temp_avg = (tempA + tempB) / 2
    temp_error = abs(tempA - tempB)

    vib_avg = (vibA + vibB) / 2
    vib_error = abs(vibA - vibB)

    temp_trend = temp_avg
    vib_trend = vib_avg

    trust_temp = calculate_trust(tempA, tempB)
    trust_vib = calculate_trust(vibA, vibB)

    trust_score = (trust_temp + trust_vib) / 2

    return {
        "temp_avg": temp_avg,
        "temp_error": temp_error,
        "vibration_avg": vib_avg,
        "vibration_error": vib_error,
        "temp_trend": temp_trend,
        "vibration_trend": vib_trend,
        "trust_score": trust_score
    }


def extract_bearing_features(sensor):

    temp_diff = abs(sensor["temp_fanSide"] - sensor["temp_pullySide"])

    vib_avg = (
        sensor["vibration_fanSide"] +
        sensor["vibration_pullySide"]
    ) / 2

    return {
        "temp_difference": temp_diff,
        "vibration_avg": vib_avg,
        "shaft_rpm": sensor["shaft_rpm"]
    }


# ---------- Lambda Handler ----------

def lambda_handler(event, context):

    nodes = event.get("nodes", [])

    if len(nodes) == 0:
        print("Empty packet")
        return {"statusCode": 200}

    # SEND RAW PAYLOAD TO ML API
    url = "https://qcjhoxbre1.execute-api.eu-north-1.amazonaws.com/ingest/ingest"

    try:
        response = http.request(
            "POST",
            url,
            body=json.dumps(event),
            headers={"Content-Type": "application/json"}
        )

        print("Sent to ML API:", response.status)
    except Exception as e:
        print("Failed to send to ML API:", str(e))
    ###
    
    timestamp = int(datetime.now(timezone.utc).timestamp())

    for node in nodes:

        if not node.get("online", False):
            continue

        values = handle_missing(node.get("v", []))

        # ---------- FAN ----------
        if node["id"] == 1:

            if len(values) < 6:
                continue

            fan_sensor = {
                "temp_A": values[0],
                "temp_B": values[1],
                "vibration_A": values[2],
                "vibration_B": values[3],
                "env_temp": values[4],
                "env_humidity": values[5]
            }

            features = extract_fan_features(fan_sensor)

            item = {

                "component": "fan",
                "timestamp": timestamp,

                "temp_avg": Decimal(str(features["temp_avg"])),
                "temp_error": Decimal(str(features["temp_error"])),

                "vibration_avg": Decimal(str(features["vibration_avg"])),
                "vibration_error": Decimal(str(features["vibration_error"])),

                "temp_trend": Decimal(str(features["temp_trend"])),
                "vibration_trend": Decimal(str(features["vibration_trend"])),

                "env_temp": Decimal(str(fan_sensor["env_temp"])),
                "env_humidity": Decimal(str(fan_sensor["env_humidity"])),

                "trust_score": Decimal(str(features["trust_score"])),

                "machine_state": "normal"
            }

            table.put_item(Item=item)

            print("Fan ML dataset record stored")


        # ---------- BEARING ----------
        elif node["id"] == 2:

            if len(values) < 5:
                continue

            bearing_sensor = {
                "temp_fanSide": values[0],
                "temp_pullySide": values[1],
                "vibration_fanSide": values[2],
                "vibration_pullySide": values[3],
                "shaft_rpm": values[4]
            }

            features = extract_bearing_features(bearing_sensor)

            item = {

                "component": "bearing",
                "timestamp": timestamp,

                "temp_fanSide": Decimal(str(bearing_sensor["temp_fanSide"])),
                "temp_pullySide": Decimal(str(bearing_sensor["temp_pullySide"])),

                "temp_difference": Decimal(str(features["temp_difference"])),

                "vibration_fanSide": Decimal(str(bearing_sensor["vibration_fanSide"])),
                "vibration_pullySide": Decimal(str(bearing_sensor["vibration_pullySide"])),

                "vibration_avg": Decimal(str(features["vibration_avg"])),

                "shaft_rpm": Decimal(str(features["shaft_rpm"])),

                "machine_state": "normal"
            }

            table.put_item(Item=item)

            print("Bearing ML dataset record stored")

    return {"statusCode": 200}