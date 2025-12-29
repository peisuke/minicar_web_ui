#!/usr/bin/env python3

import subprocess
import json
import re
import os
from flask import Flask, jsonify, request, render_template

app = Flask(__name__)

class ROSParamAPI:
    def __init__(self):
        self.target_node = "/local_nav_node"
        self.ros_env_setup = "source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=42 && export ROS_LOCALHOST_ONLY=0 && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
    
    def _run_ros_command(self, ros_command: str) -> subprocess.CompletedProcess:
        """Execute ROS2 command with proper environment setup"""
        full_command = f"{self.ros_env_setup} && {ros_command}"
        return subprocess.run(["bash", "-c", full_command], capture_output=True, text=True, timeout=5)
    
    def set_param(self, param_name: str, value) -> tuple[bool, str]:
        """Set ROS2 parameter value"""
        try:
            ros_command = f"ros2 param set {self.target_node} {param_name} {str(value)}"
            result = self._run_ros_command(ros_command)
            if result.returncode == 0:
                return True, "Parameter set successfully"
            else:
                return False, result.stderr
        except subprocess.TimeoutExpired:
            return False, "Command timeout"
        except Exception as e:
            return False, str(e)
    
    def get_param(self, param_name: str) -> tuple[bool, dict]:
        """Get ROS2 parameter value with type information"""
        try:
            ros_command = f"ros2 param get {self.target_node} {param_name}"
            result = self._run_ros_command(ros_command)
            if result.returncode == 0:
                output = result.stdout.strip()
                
                # Parse different parameter types
                if "Double value is:" in output:
                    value_str = output.split("Double value is:")[-1].strip()
                    return True, {"type": "double", "value": float(value_str)}
                elif "Integer value is:" in output:
                    value_str = output.split("Integer value is:")[-1].strip()
                    return True, {"type": "integer", "value": int(value_str)}
                elif "String value is:" in output:
                    value_str = output.split("String value is:")[-1].strip()
                    return True, {"type": "string", "value": value_str}
                elif "Boolean value is:" in output:
                    value_str = output.split("Boolean value is:")[-1].strip()
                    return True, {"type": "boolean", "value": value_str.lower() == "true"}
                elif "Parameter value is:" in output:
                    value_str = output.split("Parameter value is:")[-1].strip()
                    return True, {"type": "unknown", "value": value_str}
                else:
                    return True, {"type": "unknown", "value": output}
            else:
                return False, {"error": result.stderr}
        except subprocess.TimeoutExpired:
            return False, {"error": "Command timeout"}
        except Exception as e:
            return False, {"error": str(e)}
    
    def list_params(self) -> tuple[bool, list]:
        """List all parameters for the target node"""
        try:
            ros_command = f"ros2 param list {self.target_node}"
            result = self._run_ros_command(ros_command)
            if result.returncode == 0:
                params = [line.strip() for line in result.stdout.split('\n') if line.strip()]
                return True, params
            else:
                return False, []
        except subprocess.TimeoutExpired:
            return False, []
        except Exception as e:
            return False, []
    
    def get_ros_parameter_info(self) -> dict:
        """Get parameter configuration info for dynamic UI generation"""
        success, params = self.list_params()
        if not success:
            return {}
        
        # Parameters to exclude from UI
        excluded_params = {
            'input_real', 'input_sim', 'output_real', 'output_sim', 
            'real_ns', 'sim_ns', 'use_sim_time', 'controllers.p.dummy', 
            'controller_type_override'
        }
        
        param_config = {}
        for param_name in params:
            # Skip excluded parameters
            if param_name in excluded_params:
                continue
            try:
                ros_command = f"ros2 param describe {self.target_node} {param_name}"
                result = self._run_ros_command(ros_command)
                if result.returncode == 0:
                    config = self.parse_param_description(result.stdout, param_name)
                    if config:
                        param_config[param_name] = config
            except Exception:
                continue
        
        return param_config
    
    def parse_param_description(self, desc_text: str, param_name: str) -> dict:
        """Parse ROS2 parameter description to extract constraints and type"""
        config = {
            "control_type": "range",
            "param_type": "double",
            "min": 0.0,
            "max": 1.0,
            "step": 0.1,
            "description": "",
            "unit": ""
        }
        
        # Detect parameter type from description
        if "Type: double" in desc_text or "floating point" in desc_text.lower():
            config["param_type"] = "double"
            config["control_type"] = "range"
        elif "Type: integer" in desc_text or "integer" in desc_text.lower():
            config["param_type"] = "integer"
            config["control_type"] = "range"
        elif "Type: string" in desc_text or "string" in desc_text.lower():
            config["param_type"] = "string"
            config["control_type"] = "text"
        elif "Type: boolean" in desc_text or "boolean" in desc_text.lower():
            config["param_type"] = "boolean"
            config["control_type"] = "checkbox"
        
        # Extract description
        if "Description:" in desc_text:
            desc_match = re.search(r"Description:\s*(.+?)(?:\n|$)", desc_text)
            if desc_match:
                config["description"] = desc_match.group(1).strip()
        
        # Extract floating point range
        if "Floating point range:" in desc_text:
            range_match = re.search(r"from value:\s*([-+]?\d*\.?\d+)", desc_text)
            if range_match:
                config["min"] = float(range_match.group(1))
            
            range_match = re.search(r"to value:\s*([-+]?\d*\.?\d+)", desc_text)
            if range_match:
                config["max"] = float(range_match.group(1))
            
            step_match = re.search(r"step:\s*([-+]?\d*\.?\d+)", desc_text)
            if step_match:
                config["step"] = float(step_match.group(1))
        
        # Set default values and units based on parameter name
        param_defaults = {
            "common.target_velocity": {"min": 0.0, "max": 2.0, "step": 0.1, "unit": "m/s", "param_type": "double", "control_type": "range"},
            "common.lookahead_distance": {"min": 0.1, "max": 5.0, "step": 0.1, "unit": "m", "param_type": "double", "control_type": "range"},
            "common.max_angular_velocity": {"min": 0.1, "max": 3.0, "step": 0.1, "unit": "rad/s", "param_type": "double", "control_type": "range"},
            "common.goal_tolerance": {"min": 0.01, "max": 1.0, "step": 0.01, "unit": "m", "param_type": "double", "control_type": "range"},
            "controllers.pd.kp_angular": {"min": 0.0, "max": 10.0, "step": 0.1, "unit": "", "param_type": "double", "control_type": "range"},
            "controllers.pd.kd_angular": {"min": 0.0, "max": 5.0, "step": 0.01, "unit": "", "param_type": "double", "control_type": "range"},
            "controller_type": {"param_type": "string", "control_type": "text", "description": "Controller type (e.g., pd, pid)"}
        }
        
        if param_name in param_defaults:
            config.update(param_defaults[param_name])
        
        return config

# Initialize ROS Parameter API
ros_api = ROSParamAPI()

@app.route('/')
def index():
    """Serve main Web UI page"""
    return render_template('index.html')

@app.route('/api/param/<param_name>', methods=['POST'])
def set_parameter(param_name):
    """Set parameter value"""
    try:
        data = request.get_json()
        if 'value' not in data:
            return jsonify({"success": False, "error": "Missing 'value' field"}), 400
        
        success, message = ros_api.set_param(param_name, data['value'])
        return jsonify({"success": success, "error": None if success else message})
    except Exception as e:
        return jsonify({"success": False, "error": str(e)}), 500

@app.route('/api/param/<param_name>', methods=['GET'])
def get_parameter(param_name):
    """Get parameter value with type information"""
    try:
        success, result = ros_api.get_param(param_name)
        if success:
            return jsonify({
                "success": True,
                "value": result["value"],
                "type": result["type"],
                "error": None
            })
        else:
            return jsonify({
                "success": False,
                "value": None,
                "type": None,
                "error": result.get("error", "Unknown error")
            })
    except Exception as e:
        return jsonify({"success": False, "value": None, "type": None, "error": str(e)}), 500

@app.route('/api/params', methods=['GET'])
def list_parameters():
    """List all parameters"""
    try:
        success, params = ros_api.list_params()
        return jsonify({
            "success": success,
            "params": params if success else [],
            "error": None if success else "Failed to list parameters"
        })
    except Exception as e:
        return jsonify({"success": False, "params": [], "error": str(e)}), 500

@app.route('/api/params/config', methods=['GET'])
def get_parameters_config():
    """Get parameter configuration for dynamic UI generation"""
    try:
        config = ros_api.get_ros_parameter_info()
        return jsonify(config)
    except Exception as e:
        return jsonify({"error": str(e)}), 500

if __name__ == '__main__':
    print("🚗 Starting Navigation Parameter Web Server on port 8080...")
    print(f"Target ROS2 node: {ros_api.target_node}")
    print(f"ROS_DOMAIN_ID: {os.environ.get('ROS_DOMAIN_ID', 'not set')}")
    app.run(host='0.0.0.0', port=8080, debug=True, use_reloader=False)