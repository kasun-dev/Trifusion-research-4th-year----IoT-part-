import json
import boto3
import math
from decimal import Decimal
from datetime import datetime, timezone

dynamodb = boto3.resource('dynamodb', region_name="eu-north-1")
_dynamo_client = boto3.client('dynamodb', region_name="eu-north-1")

# Cache of confirmed-existing tables — persists across warm Lambda invocations
_confirmed_tables = set()

#threshold values for alerting
threshold_table = dynamodb.Table("sensor_thresholds")

# ---------- Utility Functions ----------
def remove_gravity_bias(raw_rms_vibration):
    """Strips the 1g Earth gravity vector from raw vibration readings."""
    if raw_rms_vibration is None:
        return None
    gravity = 9.80665
    vibration_sq = max(0.0, (float(raw_rms_vibration) ** 2) - (gravity ** 2))
    return math.sqrt(vibration_sq)

def calculate_ema(current_value, previous_ema, alpha=0.2):
    """Exponential Moving Average for tracking trends and smoothing jitter."""
    if previous_ema is None:
        return current_value
    return (current_value * alpha) + (previous_ema * (1 - alpha))
# --------------------------------------

def ensure_threshold_records(machine_id, sub_unit, sub_unit_id, sensor_dict):

    timestamp = int(datetime.now(timezone.utc).timestamp())

    for index, sensor_name in enumerate(sensor_dict.keys()):

        sensor_key = f"{sub_unit}_{sensor_name}"

        response = threshold_table.get_item(
            Key={
                "machine_id": machine_id,
                "sensor_key": sensor_key
            }
        )

        if "Item" in response:
            continue

        threshold_table.put_item(
            Item={
                "machine_id": machine_id,
                "sensor_key": sensor_key,

                "sub_unit": sub_unit,
                "sub_unit_id": sub_unit_id,

                "sensor_name": sensor_name,
                "sensor_id": index,

                "sensor_identification": sensor_name,
                "unit": "",

                "upper_limit": Decimal("0"),
                "lower_limit": Decimal("0"),

                "enable_threshold": False,

                "alert_level": "none",
                "cooldown_seconds": 0,

                "created_at": timestamp,
                "last_triggered": 0
            }
        )

        print(f"Registered new sensor threshold: {sensor_key}")

def ensure_table_exists(table_name):
    """Create the DynamoDB table if it doesn't exist. Cached per warm container."""

    if table_name in _confirmed_tables:
        return

    existing = _dynamo_client.list_tables().get("TableNames", [])

    if table_name not in existing:
        _dynamo_client.create_table(
            TableName=table_name,
            KeySchema=[
                {"AttributeName": "component", "KeyType": "HASH"},
                {"AttributeName": "timestamp",  "KeyType": "RANGE"}
            ],
            AttributeDefinitions=[
                {"AttributeName": "component", "AttributeType": "S"},
                {"AttributeName": "timestamp",  "AttributeType": "N"}
            ],
            BillingMode="PAY_PER_REQUEST"
        )
        waiter = _dynamo_client.get_waiter("table_exists")
        waiter.wait(TableName=table_name)

        _dynamo_client.update_time_to_live(
            TableName=table_name,
            TimeToLiveSpecification={
                "Enabled": True,
                "AttributeName": "expireAt"
            }
        )
        print(f"Created new DynamoDB table: {table_name}")

    _confirmed_tables.add(table_name)


def keep_last_five(table, component):
    """Keep only the last 5 records per component in this machine's table."""

    response = table.query(
        KeyConditionExpression=boto3.dynamodb.conditions.Key("component").eq(component),
        ScanIndexForward=False
    )

    items = response.get("Items", [])

    if len(items) <= 5:
        return

    for item in items[5:]:
        table.delete_item(
            Key={
                "component": item["component"],
                "timestamp": item["timestamp"]
            }
        )


def lambda_handler(event, context):

    # Identify which gateway/machine sent this packet
    gateway_id = event.get("gateway", "unknown")
    table_name = f"sensor_live_{gateway_id}"

    # Auto-create table for this gateway if it doesn't exist yet
    ensure_table_exists(table_name)

    table = dynamodb.Table(table_name)

    nodes = event.get("nodes", [])

    if len(nodes) == 0:
        print("Empty node packet ignored")
        return {"statusCode": 200}

    fan_sensor    = None
    bearing_sensor = None

    for node in nodes:

        if not node.get("online", False):
            continue

        node_id = node.get("id")
        values  = node.get("v")

        if not values:
            continue

        # -------- FAN SENSOR --------
        if node_id == 1:

            if len(values) < 6:
                continue

            fan_sensor = {
                "temp_A":      values[0],
                "temp_B":      values[1],
                "vibration_A": remove_gravity_bias(values[2]),
                "vibration_B": remove_gravity_bias(values[3]),
                "env_temp":    values[4],
                "env_humidity": values[5]
            }
            ensure_threshold_records(gateway_id, "fan", 1, fan_sensor)

        # -------- BEARING SENSOR --------
        elif node_id == 2:

            if len(values) < 5:
                continue

            bearing_sensor = {
                "temp_fanSide":        values[0],
                "temp_pullySide":      values[1],
                "vibration_fanSide":   remove_gravity_bias(values[3]),
                "vibration_pullySide": remove_gravity_bias(values[2]),
                "shaft_rpm":           values[4]
            }
            ensure_threshold_records(gateway_id, "bearing", 2, bearing_sensor)

    if fan_sensor is None and bearing_sensor is None:
        print("No valid online sensor data")
        return {"statusCode": 200}

    timestamp = int(datetime.now(timezone.utc).timestamp())
    expire_at  = timestamp + 60

    # -------- FAN PROCESSING --------
    fan_ml_features = None

    if fan_sensor:

        temp_avg   = (fan_sensor["temp_A"] + fan_sensor["temp_B"]) / 2
        temp_error = abs(fan_sensor["temp_A"] - fan_sensor["temp_B"])
        vib_avg    = (fan_sensor["vibration_A"] + fan_sensor["vibration_B"]) / 2
        vib_error  = abs(fan_sensor["vibration_A"] - fan_sensor["vibration_B"])

        fan_ml_features = {
            "component":       "fan",
            "timestamp":       timestamp,
            "temp_avg":        temp_avg,
            "temp_error":      temp_error,
            "vibration_avg":   vib_avg,
            "vibration_error": vib_error,
            "env_temp":        fan_sensor["env_temp"],
            "env_humidity":    fan_sensor["env_humidity"]
        }

    # -------- BEARING PROCESSING --------
    bearing_ml_features = None

    if bearing_sensor:
        
        # --- FIX FOR RPM JITTER (EMA) ---
        raw_rpm = bearing_sensor["shaft_rpm"]
        prev_rpm = raw_rpm # Default to raw if there is no history yet
        try:
            # Fetch the very last bearing record to get the previous smoothed RPM
            response = table.query(
                KeyConditionExpression=boto3.dynamodb.conditions.Key("component").eq("bearing"),
                ScanIndexForward=False,
                Limit=1
            )
            if response.get("Items"):
                prev_rpm = float(response["Items"][0].get("shaft_rpm", raw_rpm))
        except Exception as e:
            print("Could not fetch previous RPM for smoothing:", e)

        # Smooth out the RPM (Alpha=0.2 means 20% new reading, 80% historical trend)
        smoothed_rpm = calculate_ema(raw_rpm, prev_rpm, alpha=0.2)
        # --------------------------------

        bearing_ml_features = {
            "component":           "bearing",
            "timestamp":           timestamp,
            "temp_fanSide":        bearing_sensor["temp_fanSide"],
            "temp_pullySide":      bearing_sensor["temp_pullySide"],
            "temp_difference":     abs(bearing_sensor["temp_fanSide"] - bearing_sensor["temp_pullySide"]),
            "vibration_fanSide":   bearing_sensor["vibration_fanSide"],
            "vibration_pullySide": bearing_sensor["vibration_pullySide"],
            "shaft_rpm":           smoothed_rpm  # <-- Now using the smoothed, stable RPM
        }

    # -------- FAN → DYNAMODB --------
    if fan_ml_features:
        table.put_item(
            Item={
                "component":       "fan",
                "timestamp":       timestamp,
                "gateway_id":      gateway_id,
                "expireAt":        expire_at,
                "temp_avg":        Decimal(str(fan_ml_features["temp_avg"])),
                "temp_error":      Decimal(str(fan_ml_features["temp_error"])),
                "vibration_avg":   Decimal(str(fan_ml_features["vibration_avg"])),
                "vibration_error": Decimal(str(fan_ml_features["vibration_error"])),
                "env_temp":        Decimal(str(fan_ml_features["env_temp"])),
                "env_humidity":    Decimal(str(fan_ml_features["env_humidity"]))
            }
        )
        keep_last_five(table, "fan")

    # -------- BEARING → DYNAMODB --------
    if bearing_ml_features:
        table.put_item(
            Item={
                "component":           "bearing",
                "timestamp":           timestamp,
                "gateway_id":          gateway_id,
                "expireAt":            expire_at,
                "temp_fanSide":        Decimal(str(bearing_ml_features["temp_fanSide"])),
                "temp_pullySide":      Decimal(str(bearing_ml_features["temp_pullySide"])),
                "temp_difference":     Decimal(str(bearing_ml_features["temp_difference"])),
                "vibration_fanSide":   Decimal(str(bearing_ml_features["vibration_fanSide"])),
                "vibration_pullySide": Decimal(str(bearing_ml_features["vibration_pullySide"])),
                "shaft_rpm":           int(round(bearing_ml_features["shaft_rpm"]))
            }
        )
        keep_last_five(table, "bearing")

    # Print output (CloudWatch)
    if fan_ml_features:
        print("Fan ML Data")
        print(json.dumps(fan_ml_features))

    if bearing_ml_features:
        print("Bearing ML Data")
        print(json.dumps(bearing_ml_features))

    return {"statusCode": 200}