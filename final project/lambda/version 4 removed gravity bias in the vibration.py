import json
import boto3
import math
from decimal import Decimal
from datetime import datetime, timezone
from boto3.dynamodb.conditions import Key
import urllib3

http = urllib3.PoolManager()
dynamodb = boto3.resource('dynamodb')
# Pointing to the new table
table = dynamodb.Table('vacuum_blower_ml_features_v2')

# ---------- Advanced Utility Functions ----------

def remove_gravity_bias(raw_rms_vibration):
    """Removes the Earth's 1g static gravity vector from the absolute acceleration magnitude."""
    if raw_rms_vibration is None:
        return None
    
    gravity = 9.80665 # Standard gravity in m/s^2
    # Prevent negative numbers inside sqrt due to minor sensor noise below 1g
    vibration_sq = max(0.0, (float(raw_rms_vibration) ** 2) - (gravity ** 2))
    return math.sqrt(vibration_sq)

def calculate_trust(a, b):
    """Only used for redundant sensors (Fan)"""
    if a is None or b is None:
        return 0.5 # Drop trust significantly if one redundant sensor is missing
        
    diff = abs(a - b)
    if max(a, b) == 0:
        return 1.0
    trust = 1 - (diff / max(a, b))
    return max(0.0, trust)

def smart_impute(val_a, val_b):
    """Only used for redundant sensors (Fan)"""
    if val_a is None and val_b is not None:
        return val_b, val_b
    if val_b is None and val_a is not None:
        return val_a, val_a
    return val_a, val_b

def calculate_ema(current_value, previous_ema, alpha=0.1):
    """Exponential Moving Average for tracking trends."""
    if previous_ema is None:
        return current_value
    return (current_value * alpha) + (previous_ema * (1 - alpha))

def get_last_record(component_name):
    """Fetches the most recent record to calculate derivatives and EMA trends."""
    try:
        response = table.query(
            KeyConditionExpression=Key('component').eq(component_name),
            ScanIndexForward=False, # Gets the latest timestamp first
            Limit=1
        )
        items = response.get('Items', [])
        return items[0] if items else None
    except Exception as e:
        print(f"Failed to fetch last record for {component_name}: {e}")
        return None

def safe_divide(numerator, denominator):
    return numerator / denominator if denominator and denominator > 0 else 0

# ---------- Feature Extraction ----------

def extract_fan_features(sensor, last_record):
    # 1. Capture Raw Values and STRIP GRAVITY immediately
    tempA_raw = sensor.get("temp_A")
    tempB_raw = sensor.get("temp_B")
    vibA_raw = remove_gravity_bias(sensor.get("vibration_A"))
    vibB_raw = remove_gravity_bias(sensor.get("vibration_B"))
    
    # Redundancy Fallback Imputation (For calculations only)
    tempA, tempB = smart_impute(tempA_raw, tempB_raw)
    vibA, vibB = smart_impute(vibA_raw, vibB_raw)
    
    if tempA is None or vibA is None:
        return None # Critical failure on both redundant sensors, skip record

    temp_avg = (tempA + tempB) / 2
    temp_error = abs(tempA - tempB)
    vib_avg = (vibA + vibB) / 2
    vib_error = abs(vibA - vibB)
    
    # Contextual Feature: Temperature above ambient
    env_temp = sensor.get("env_temp", temp_avg)
    delta_t_ambient = temp_avg - env_temp

    # Trust Calculation (Because they are redundant)
    trust_score = (calculate_trust(tempA, tempB) + calculate_trust(vibA, vibB)) / 2

    # Time-Series Engineering (EMA and Rate of Change)
    prev_temp_ema = float(last_record.get('temp_trend', temp_avg)) if last_record else temp_avg
    prev_vib_ema = float(last_record.get('vibration_trend', vib_avg)) if last_record else vib_avg
    
    temp_trend = calculate_ema(temp_avg, prev_temp_ema)
    vib_trend = calculate_ema(vib_avg, prev_vib_ema)
    
    temp_rate_of_change = temp_avg - float(last_record.get('temp_avg', temp_avg)) if last_record else 0
    vib_rate_of_change = vib_avg - float(last_record.get('vibration_avg', vib_avg)) if last_record else 0

    return {
        # --- RAW DATA (Now stripped of gravity) ---
        "temp_A_raw": tempA_raw,
        "temp_B_raw": tempB_raw,
        "vibration_A_raw": vibA_raw,
        "vibration_B_raw": vibB_raw,
        
        # --- ML FEATURES ---
        "temp_avg": temp_avg,
        "temp_error": temp_error,
        "vibration_avg": vib_avg,
        "vibration_error": vib_error,
        "delta_t_ambient": delta_t_ambient,
        "temp_trend": temp_trend,
        "vibration_trend": vib_trend,
        "temp_rate_of_change": temp_rate_of_change,
        "vib_rate_of_change": vib_rate_of_change,
        "trust_score": trust_score
    }

def extract_bearing_features(sensor, last_record):
    # 1. Capture Raw Values and STRIP GRAVITY immediately
    temp_fanSide = sensor.get("temp_fanSide")
    temp_pullySide = sensor.get("temp_pullySide")
    vib_fanSide_raw = remove_gravity_bias(sensor.get("vibration_fanSide"))
    vib_pullySide_raw = remove_gravity_bias(sensor.get("vibration_pullySide"))
    shaft_rpm = sensor.get("shaft_rpm", 0)
    
    # If any bearing sensor drops out completely, we cannot accurately assess the shaft balance
    if None in [temp_fanSide, temp_pullySide, vib_fanSide_raw, vib_pullySide_raw]:
        return None

    # Shaft-wide averages and physical gradients
    temp_avg = (temp_fanSide + temp_pullySide) / 2
    temp_difference = abs(temp_fanSide - temp_pullySide)
    vib_avg = (vib_fanSide_raw + vib_pullySide_raw) / 2
    
    # Contextual Feature: RPM Smoothing (Anti-Jitter)
    # The optical sensor has a +/- 60 RPM jitter. We smooth it out before dividing vibration by it.
    prev_rpm_ema = float(last_record.get('shaft_rpm_ema', shaft_rpm)) if last_record else shaft_rpm
    smoothed_rpm = calculate_ema(shaft_rpm, prev_rpm_ema, alpha=0.2) # 20% new, 80% history

    norm_vibration = safe_divide(vib_avg, smoothed_rpm)

    # Time-Series Engineering
    prev_temp_ema = float(last_record.get('temp_trend', temp_avg)) if last_record else temp_avg
    prev_vib_ema = float(last_record.get('vibration_trend', vib_avg)) if last_record else vib_avg
    
    temp_trend = calculate_ema(temp_avg, prev_temp_ema)
    vib_trend = calculate_ema(vib_avg, prev_vib_ema)
    
    temp_rate_of_change = temp_avg - float(last_record.get('temp_avg', temp_avg)) if last_record else 0
    vib_rate_of_change = vib_avg - float(last_record.get('vibration_avg', vib_avg)) if last_record else 0

    return {
        # --- RAW DATA (Now stripped of gravity) ---
        "temp_fanSide_raw": temp_fanSide,
        "temp_pullySide_raw": temp_pullySide,
        "vibration_fanSide_raw": vib_fanSide_raw,
        "vibration_pullySide_raw": vib_pullySide_raw,
        "shaft_rpm_raw": shaft_rpm,
        
        # --- ML FEATURES ---
        "temp_avg": temp_avg,
        "temp_difference": temp_difference,
        "vibration_avg": vib_avg,
        "shaft_rpm_ema": smoothed_rpm, # Store smoothed RPM to fetch on next run
        "norm_vibration": norm_vibration,
        "temp_trend": temp_trend,
        "vibration_trend": vib_trend,
        "temp_rate_of_change": temp_rate_of_change,
        "vib_rate_of_change": vib_rate_of_change
    }

# ---------- Lambda Handler ----------

def lambda_handler(event, context):

    nodes = event.get("nodes", [])
    if len(nodes) == 0:
        return {"statusCode": 200, "body": "Empty packet"}

    # ML API Forwarding
    url = "https://qcjhoxbre1.execute-api.eu-north-1.amazonaws.com/ingest/ingest"
    try:
        http.request("POST", url, body=json.dumps(event), headers={"Content-Type": "application/json"})
    except Exception as e:
        print("Failed to send to ML API:", str(e))
    
    timestamp = int(datetime.now(timezone.utc).timestamp())

    for node in nodes:
        # Determine the component name for logging purposes
        component_name = "fan" if node["id"] == 1 else "bearing" if node["id"] == 2 else "unknown"
        
        # --- OFFLINE HANDLING ---
        if not node.get("online", False):
            if component_name != "unknown":
                offline_item = {
                    "component": component_name,
                    "timestamp": timestamp,
                    "machine_state": "sensor_offline",
                    "trust_score": Decimal('0.0')
                }
                table.put_item(Item=offline_item)
                print(f"{component_name.capitalize()} sensor is offline. Event logged.")
            continue # Skip to the next node

        # --- ONLINE HANDLING ---
        values = node.get("v", [])
        
        # ---------- FAN ----------
        if node["id"] == 1 and len(values) >= 6:
            fan_sensor = {
                "temp_A": values[0], "temp_B": values[1],
                "vibration_A": values[2], "vibration_B": values[3],
                "env_temp": values[4], "env_humidity": values[5]
            }
            
            last_record = get_last_record("fan")
            features = extract_fan_features(fan_sensor, last_record)
            
            if features:
                item = {
                    "component": "fan",
                    "timestamp": timestamp,
                    "env_temp": Decimal(str(fan_sensor["env_temp"])) if fan_sensor["env_temp"] is not None else None,
                    "env_humidity": Decimal(str(fan_sensor["env_humidity"])) if fan_sensor["env_humidity"] is not None else None,
                    "machine_state": "normal"
                }
                
                # Dynamically write all raw values and calculated features
                for key, val in features.items():
                    if val is not None: 
                        item[key] = Decimal(str(val))
                        
                # Remove None attributes before sending to DynamoDB
                item = {k: v for k, v in item.items() if v is not None}
                table.put_item(Item=item)

        # ---------- BEARING ----------
        elif node["id"] == 2 and len(values) >= 5:
            bearing_sensor = {
                "temp_fanSide": values[0], "temp_pullySide": values[1],
                "vibration_fanSide": values[2], "vibration_pullySide": values[3],
                "shaft_rpm": values[4]
            }
            
            last_record = get_last_record("bearing")
            features = extract_bearing_features(bearing_sensor, last_record)
            
            if features:
                item = {
                    "component": "bearing",
                    "timestamp": timestamp,
                    "machine_state": "normal"
                }
                
                for key, val in features.items():
                    if val is not None:
                        item[key] = Decimal(str(val))
                        
                item = {k: v for k, v in item.items() if v is not None}
                table.put_item(Item=item)

    return {"statusCode": 200, "body": "Success"}