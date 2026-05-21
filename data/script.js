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

const filterOptions = [
  { id: 'filter-complementary', label: 'Complementary Filter' },
  { id: 'filter-kalman', label: 'Kalman Filter' },
  { id: 'filter-extendedKalman', label: 'Extended Kalman Filter'}
];

// Utility: debounce calls to avoid flooding the ESP32 with requests
function debounce(fn, wait) {
  let timer = null;
  return function(...args) {
    clearTimeout(timer);
    timer = setTimeout(() => fn.apply(this, args), wait);
  };
  console.log("Next call in :", )
}

async function loadStoredValues() {
  try {
    const response = await fetch("stored_values.json");
    if (!response.ok) {
      throw new Error("Failed to load stored values");
    }

    const storedValues = await response.json();
    window.storedValues = storedValues || {};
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

function renderFilterOptions() {
  const container = document.getElementById('filterCheckboxes');
  if (!container) return;

  filterOptions.forEach((filter, index) => {
    const wrapper = document.createElement('label');
    wrapper.className = 'filter-checkbox';

    const checkbox = document.createElement('input');
    checkbox.type = 'checkbox';
    checkbox.id = filter.id;
    checkbox.checked = index === 0;
    checkbox.addEventListener('change', handleFilterCheckboxChange);

    const labelText = document.createTextNode(` ${filter.label}`);

    wrapper.appendChild(checkbox);
    wrapper.appendChild(labelText);
    container.appendChild(wrapper);
  });

  updateSelectedFilters();
}

function handleFilterCheckboxChange(event) {
  const changedCheckbox = event.target;

  if (changedCheckbox.checked) {
    filterOptions.forEach((filter) => {
      if (filter.id !== changedCheckbox.id) {
        const otherCheckbox = document.getElementById(filter.id);
        if (otherCheckbox) {
          otherCheckbox.checked = false;
        }
      }
    });
  } else {
    const anyChecked = filterOptions.some((filter) => {
      const checkbox = document.getElementById(filter.id);
      return checkbox && checkbox.checked;
    });

    if (!anyChecked) {
      const fallbackFilter = filterOptions.find((filter) => filter.id !== changedCheckbox.id);
      if ( fallbackFilter ) {
        const fallbackCheckbox = document.getElementById(fallbackFilter.id);
        if (fallbackCheckbox) {
          fallbackCheckbox.checked = true;
        }
      }
    }
  }

  updateSelectedFilters();
}

function updateSelectedFilters() {
  const list = document.getElementById('activeFiltersList');
  if (!list) return;

  list.innerHTML = '';
  filterOptions.forEach((filter) => {
    const checkbox = document.getElementById(filter.id);
    if (checkbox && checkbox.checked) {
      const item = document.createElement('li');
      item.textContent = filter.label;
      list.appendChild(item);
    }
  });
  renderFilterParams();
}

document.addEventListener("DOMContentLoaded", () => {
  loadStoredValues();
  renderFilterOptions();
});

function renderFilterParams() {
  const container = document.getElementById('filterParams');
  const status = document.getElementById('sendFilterStatus');
  if (!container) return;
  container.innerHTML = '';
  if (status) status.innerText = '';

  // find selected filter
  const selected = filterOptions.find((f) => {
    const cb = document.getElementById(f.id);
    return cb && cb.checked;
  });
  if (!selected) return;

  if (selected.id === 'filter-complementary') {
    const label = document.createElement('label');
    label.textContent = 'Alpha';
    const input = document.createElement('input');
    input.type = 'range';
    input.id = 'alpha';
    input.min = '0';
    input.max = '1';
    input.step = '0.01';
    const defaultVal = (window.storedValues && window.storedValues.alpha !== undefined) ? window.storedValues.alpha : 0.98;
    input.value = String(defaultVal);
    const valueSpan = document.createElement('span');
    valueSpan.id = 'alpha_value';
    valueSpan.style.marginLeft = '8px';
    valueSpan.textContent = parseFloat(input.value).toFixed(2);
    input.addEventListener('input', () => {
      valueSpan.textContent = parseFloat(input.value).toFixed(2);
    });
    input.addEventListener('input', debounce(sendFilterParams, 250));
    container.appendChild(label);
    container.appendChild(input);
    container.appendChild(valueSpan);
  } else if (selected.id === 'filter-kalman') {
    const label1 = document.createElement('label');
    label1.textContent = 'Model uncertainty';
    const input1 = document.createElement('input');
    input1.type = 'range';
    input1.id = 'kalman_model_uncertainty';
    input1.min = '1';
    input1.max = '6';
    input1.step = '0.1';
    const defaultModel = (window.storedValues && window.storedValues.kalman_model_uncertainty !== undefined) ? window.storedValues.kalman_model_uncertainty : 1.0;
    input1.value = String(defaultModel);
    const modelSpan = document.createElement('span');
    modelSpan.id = 'kalman_model_value';
    modelSpan.style.marginLeft = '8px';
    modelSpan.textContent = parseFloat(input1.value).toFixed(2);
    input1.addEventListener('input', () => {
      modelSpan.textContent = parseFloat(input1.value).toFixed(2);
    });
    input1.addEventListener('input', debounce(sendFilterParams, 250));

    const label2 = document.createElement('label');
    label2.textContent = 'Measurement uncertainty';
    const input2 = document.createElement('input');
    input2.type = 'range';
    input2.id = 'kalman_measurement_uncertainty';
    input2.min = '0.01';
    input2.max = '0.9';
    input2.step = '0.01';
    const defaultMeas = (window.storedValues && window.storedValues.kalman_measurement_uncertainty !== undefined) ? window.storedValues.kalman_measurement_uncertainty : 0.1;
    input2.value = String(defaultMeas);
    const measSpan = document.createElement('span');
    measSpan.id = 'kalman_meas_value';
    measSpan.style.marginLeft = '8px';
    measSpan.textContent = parseFloat(input2.value).toFixed(2);
    input2.addEventListener('input', () => {
      measSpan.textContent = parseFloat(input2.value).toFixed(2);
    });
    input2.addEventListener('input', debounce(sendFilterParams, 250));

    container.appendChild(label1);
    container.appendChild(input1);
    container.appendChild(modelSpan);
    container.appendChild(label2);
    container.appendChild(input2);
    container.appendChild(measSpan);
  }

  // add update button
  const btn = document.createElement('button');
  btn.textContent = 'Update filter parameters';
  btn.addEventListener('click', sendFilterParams);
  container.appendChild(btn);
}

function sendFilterParams() {
  const status = document.getElementById('sendFilterStatus');
  const selected = filterOptions.find((f) => {
    const cb = document.getElementById(f.id);
    return cb && cb.checked;
  });
  if (!selected) return;

  let url = '/setFilterParams?filter=' + encodeURIComponent(selected.id);
  if (selected.id === 'filter-complementary') {
    const alpha = document.getElementById('alpha')?.value || '';
    url += '&alpha=' + encodeURIComponent(alpha);
  } else if (selected.id === 'filter-kalman') {
    const model = document.getElementById('kalman_model_uncertainty')?.value || '';
    const meas = document.getElementById('kalman_measurement_uncertainty')?.value || '';
    url += '&model_uncertainty=' + encodeURIComponent(model) + '&measurement_uncertainty=' + encodeURIComponent(meas);
  }

  fetch(url)
    .then((res) => {
      if (!res.ok) throw new Error('ESP32 error');
      return res.text();
    })
    .then((text) => {
      if (status) {
        status.innerText = 'Filter params sent';
        status.style.color = 'green';
      }
    })
    .catch((err) => {
      if (status) {
        status.innerText = "Can't reach ESP32";
        status.style.color = 'red';
      }
    });
}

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
