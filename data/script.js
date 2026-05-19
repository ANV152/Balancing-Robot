function sendPID() {
  const kp = document.getElementById("kp").value;
  const ki = document.getElementById("ki").value;
  const kd = document.getElementById("kd").value;

  fetch(`/setPID?kp=${kp}&ki=${ki}&kd=${kd}`);
}

function incrementSetpoint() {
  const input = document.getElementById("setpoint");
  const currentValue = parseFloat(input.value) || 0;
  input.value = (currentValue + 0.1).toFixed(1);
}

function decrementSetpoint() {
  const input = document.getElementById("setpoint");
  const currentValue = parseFloat(input.value) || 0;
  input.value = (currentValue - 0.1).toFixed(1);
}

async function loadStoredValues() {
  try {
    const response = await fetch("stored_values.json");
    if (!response.ok) {
      throw new Error("Failed to load stored values");
    }

    const storedValues = await response.json();
    ["kp", "ki", "kd", "setpoint"].forEach((key) => {
      const input = document.getElementById(key);
      if (input && storedValues[key] !== undefined && storedValues[key] !== null) {
        input.value = String(storedValues[key]);
      }
    });
  } catch (error) {
    console.error("Could not load stored values:", error);
  }
}

document.addEventListener("DOMContentLoaded", loadStoredValues);

function sendSetpoint(){
    const setpoint_sent = document.getElementById("sendSetpoint")
    const setpoint = document.getElementById("setpoint").value;
    fetch('/setSetpoint?setpoint=' + setpoint)
        .then(response=>{
            if(!response.ok){
                throw new Error("ESP32 error");
            }
            return response.text();
        })
        .then(text=>{
            setpoint_sent.innerText = "Setpoint sent: "+ setpoint;
            setpoint_sent.style.color = "green";
        })
        .catch(error =>{
            setpoint_sent.innerText = "Can't reach ESP32";
            setpoint_sent.style.color = "red";
        });
}
