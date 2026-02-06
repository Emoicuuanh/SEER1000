const char htmlPage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">

<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>AGV Test Function</title>

    <style>
        body {
            font-family: Arial, sans-serif;
            background-color: #f4f4f4;
            margin: 0;
            padding: 20px;
        }

        #adc-values {
            display: flex;
            flex-direction: column;
            gap: 5px;
        }

        .status-testcase {
            padding: 10px;
            border: 1px solid #ccc;
            border-radius: 5px;
        }

        .status-value {
            font-weight: bold;
        }

        #adc-controls {
            margin-top: 20px;
        }

        #adc-controls button {
            padding: 10px 15px;
            margin-right: 10px;
            border: none;
            border-radius: 5px;
            background-color: #007bff;
            color: white;
            cursor: pointer;
        }

        #adc-controls button:hover {
            background-color: #0056b3;
        }

        .test-section {
            margin: 10px;
            padding: 20px;
            border: 1px solid #ddd;
            border-radius: 10px;
            background-color: #f9f9f9;
        }

        .test-section h2 {
            margin-top: 0;
        }

        #test-container {
            display: grid;
            grid-template-columns: repeat(auto-fit, minmax(320px, 1fr));
            gap: 5px;
        }

        .zone-output {
            display: grid;
            grid-template-columns: repeat(auto-fill, minmax(75px, 1fr));
            align-items: center;
            gap: 10px;
        }

        .output-checkboxes {
            display: flex;
            align-items: center;
            border: #ccc;
            border-radius: 5px;
            padding: 5px;
            background-color: #fff;
            box-shadow: 0 1px 3px rgba(0, 0, 0, 0.1);
        }

        .output-checkboxes label {
            margin-right: 2px;
        }

        .output-checkboxes input[type="checkbox"] {
            width: 20px;
            height: 20px;
        }

        .zone-input {
            display: grid;
            grid-template-columns: repeat(auto-fill, minmax(75px, 1fr));
            align-items: center;
            gap: 10px;
        }

        .input-checkboxes {
            display: flex;
            align-items: center;
            border: #ccc;
            border-radius: 5px;
            padding: 5px;
            background-color: #fff;
            box-shadow: 0 1px 3px rgba(0, 0, 0, 0.1);
        }

        .btn {
            padding: 10px 15px;
            border: none;
            border-radius: 5px;
            background-color: #dc3545;
            color: white;
            cursor: pointer;
        }

        .communication {
            margin-top: 10px;
            padding: 20px;
            border: 1px solid #ddd;
            border-radius: 10px;
            background-color: #f9f9f9;
        }

        .show-receive-zone {
            padding: 10px;
            border: 1px solid #ccc;
            border-radius: 5px;
            background-color: #fff;
            min-height: 175px;
            max-height: 200px;
            overflow-y: auto;
        }

        .send-zone {
            display: flex;
            align-items: center;
            gap: 10px;
        }

        .send-zone input[type="text"] {
            flex: 1;
            padding: 10px;
            border: 1px solid #ccc;
            border-radius: 5px;
        }

        .send-zone button {
            padding: 10px 15px;
            border: none;
            border-radius: 5px;
            background-color: #007bff;
            color: white;
            cursor: pointer;
        }

        .send-zone button:hover {
            background-color: #0056b3;
        }

        .receive-zone {
            margin-top: 20px;
        }

        .receive-zone h3 {
            margin-top: 0;
        }
    </style>
</head>

<body>
    <div id="test-container">
        <!-- show 4 chanel ADC -->
        <div id="adc-test" class="test-section">
            <h2>ADC Channels</h2>
            <p>These values are updated in real-time during the test.</p>
            <div id="adc-values">
                <div id="adc1" class="status-testcase">ADC1: <span class="status-value">0</span></div>
                <div id="adc2" class="status-testcase">ADC2: <span class="status-value">0</span></div>
                <div id="adc3" class="status-testcase">ADC3: <span class="status-value">0</span></div>
                <div id="adc4" class="status-testcase">ADC4: <span class="status-value">0</span></div>
            </div>
            <div id="adc-controls">
                <button id="start-test" onclick="sendCommand('start-get-adc')">Start Test</button>
                <button id="stop-test" onclick="sendCommand('stop-get-adc')">Stop Test</button>
            </div>
        </div>
        <!-- show AGV test Output function -->
        <div id="output-function" class="test-section">
            <h2>OUTPUT Function
                <input type="checkbox" id="output-checkbox-all" onclick="toggleAllOutputs(this.checked)">
            </h2>
            <div id="zone-output" class="zone-output">
            </div>
        </div>

        <!-- show Input Function -->
        <div id="input-function" class="test-section">
            <h2>INPUT Function
                <input type="submit" name="clear-input" id="clear-input" class="btn btn-danger" value="Clear Input">
            </h2>
            <div id="zone-input" class="zone-input">
            </div>
        </div>

        <!-- Communication -->
        <div class="rs232 communication">
            <h2>RS232 Communication</h2>
            <div class="send-zone">
                <input type="text" id="rs232-send" placeholder="Enter command">
                <button onclick="sendCommand_communication('rs232-send')">Send</button>
                <button onclick="clearReceive('rs232-receive')">Clear</button>
            </div>

            <div class="receive-zone">
                <h3>Received Data:</h3>
                <label for="rs232-receive"></label>
                <div id="rs232-receive" class="show-receive-zone"></div>
            </div>
        </div>
        <!-- Communication RS485 -->
        <div class="rs485_1 communication">
            <h2>RS485 Communication</h2>
            <div class="send-zone">
                <input type="text" id="rs485-1-send" placeholder="Enter command">
                <button onclick="sendCommand_communication('rs485-1-send')">Send</button>
                <button onclick="clearReceive('rs485-1-receive')">Clear</button>
            </div>

            <div class="receive-zone">
                <h3>Received Data:</h3>
                <label for="rs485-1-receive"></label>
                <div id="rs485-1-receive" class="show-receive-zone"></div>
            </div>

        </div>

        <div class="rs485_2 communication">
            <h2>RS485 Communication 2</h2>
            <div class="send-zone">
                <input type="text" id="rs485-2-send" placeholder="Enter command">
                <button onclick="sendCommand_communication('rs485-2-send')">Send</button>
                <button onclick="clearReceive('rs485-2-receive')">Clear</button>

            </div>

            <div class="receive-zone">
                <h3>Received Data:</h3>
                <label for="rs485-2-receive"></label>
                <div id="rs485-2-receive" class="show-receive-zone"></div>
            </div>
        </div>

        <script>
            let adcInterval = null;

            // render the input function with 20 checkboxes
            const inputFunction = document.getElementById('zone-input');

            for (let i = 0; i < 20; i++) {
                const div = document.createElement('div');
                div.className = 'input-checkboxes';
                const label = document.createElement('label');
                label.htmlFor = `input-indicator-X${i}`;
                label.textContent = `X${i}`;
                const indicator = document.createElement('span');
                indicator.id = `input-indicator-X${i}`;
                indicator.style.display = 'inline-block';
                indicator.style.width = '20px';
                indicator.style.height = '20px';
                indicator.style.marginLeft = '8px';
                indicator.style.borderRadius = '50%';
                indicator.style.backgroundColor = '#ccc'; // inactive by default
                indicator.style.border = '1px solid #888';
                div.appendChild(label);
                div.appendChild(indicator);
                inputFunction.appendChild(div);
            }

            function updateInputs() {
                fetch('/get-inputs')
                    .then(response => response.json())
                    .then(data => {
                        for (let i = 0; i < 20; i++) {
                            const indicator = document.getElementById(`input-indicator-X${i}`);
                            if (indicator) {
                                if (data[`X${i}`] === 1) {
                                    indicator.style.backgroundColor = '#ffe066';
                                    indicator.style.boxShadow = '0 0 5px #ffd700';
                                    indicator.style.border = '2px solid #ffd700';
                                } else {
                                    indicator.style.backgroundColor = '#ccc';
                                    indicator.style.boxShadow = '';
                                    indicator.style.border = '1px solid #888';
                                }
                            }
                        }
                    })
                    .catch(err => {
                        console.error('Lỗi khi lấy trạng thái input:', err);
                    });
            }

            setInterval(updateInputs, 1000); // cập nhật mỗi 1 giây

            // render the output function with 17 checkboxes
            const outputFunction = document.getElementById('zone-output');

            for (let i = 0; i < 17; i++) {

                const div = document.createElement('div');
                div.className = 'output-checkboxes';
                const label = document.createElement('label');
                label.htmlFor = `output-checkbox-X${i}`;
                label.textContent = `Y${i}`;
                const checkbox = document.createElement('input');
                checkbox.type = 'checkbox';
                checkbox.id = `output-checkbox-Y${i}`;
                checkbox.onclick = () => sendOutputCommand(`${i}`, checkbox.checked ? 'ON' : 'OFF');
                div.appendChild(label);
                div.appendChild(checkbox);
                outputFunction.appendChild(div);
            }

            function sendOutputCommand(channel, state) {
                console.log(`Gửi lệnh xuống channel=${channel}, state=${state}`);
                fetch(`/set-output?channel=${channel}&state=${state}`)
                    .then(response => response.text())
                    .then(data => {
                        console.log(`Phản hồi từ Arduino:`, data);
                    })
                    .catch(err => {
                        console.error('Lỗi khi gửi lệnh output:', err);
                    });
            }

            function toggleAllOutputs(checked) {
                const checkboxes = document.querySelectorAll('.output-checkboxes input[type="checkbox"]');
                checkboxes.forEach(checkbox => {
                    checkbox.checked = checked;
                    sendOutputCommand(checkbox.id.replace('output-checkbox-Y', ''), checked ? 'ON' : 'OFF');
                });
            }

            function sendCommandAllOutput(state) {
                // thay đổi tất cả các checkbox
                const checkboxes = document.querySelectorAll('.output-checkboxes input[type="checkbox"]');
                checkboxes.forEach(checkbox => {
                    checkbox.checked = state;
                });

                fetch(`/set-all-output?state=${state ? 'ON' : 'OFF'}`)
                    .then(response => response.text())
                    .then(data => {
                        console.log(`Phản hồi từ Arduino:`, data);
                    })
                    .catch(err => {
                        console.error('Lỗi khi gửi lệnh all output:', err);
                    });
            }

            function sendCommand_communication(commandId) {
                const commandInput = document.getElementById(commandId);
                const command = commandInput.value.trim();
                const receiveId = commandId.replace('-send', '');
                const message = `${receiveId}:${command}`;
                if (command) {
                    fetch(`/send-command?command=${encodeURIComponent(message)}`)
                        .then(response => response.text())
                        .then(data => {
                            console.log(`Phản hồi từ Arduino:`, data);
                            // document.getElementById(`${commandId}-receive`).innerHTML += `<div>${data}</div>`;
                            commandInput.value = ''; // clear input after sending
                        })
                        .catch(err => {
                            console.error('Lỗi khi gửi lệnh:', err);
                        });
                } else {
                    alert('Vui lòng nhập lệnh trước khi gửi.');
                }
            }

            function clearReceive(elementId) {
                const output = document.getElementById(elementId);
                output.innerHTML = ''; // Xóa toàn bộ nội dung
            }

            function sendCommand(cmd) {
                fetch('/' + cmd)
                    .then(response => response.text())
                    .then(data => {
                        console.log('Phản hồi từ Arduino:', data);
                        if (cmd === 'start-get-adc') {
                            adcInterval = setInterval(getADCValues, 1000); // mỗi giây
                        } else if (cmd === 'stop-get-adc') {
                            clearInterval(adcInterval);
                        }
                    })
                    .catch(error => {
                        console.error('Lỗi khi gửi lệnh:', error);
                    });
            }

            function pollPort(portId, elementId) {
                fetch(`/get-receive?port=${portId}`)
                    .then(res => res.text())
                    .then(data => {
                        if (data.trim().length > 0) {
                            const output = document.getElementById(elementId);
                            const newLine = document.createElement('div');
                            newLine.textContent = data;
                            output.appendChild(newLine);
                            output.scrollTop = output.scrollHeight; // Auto scroll
                        }
                    })
                    .catch(err => console.error(`Lỗi khi polling ${portId}:`, err));
            }

            setInterval(() => {
                pollPort('rs232', 'rs232-receive');
                pollPort('rs485-1', 'rs485-1-receive');
                pollPort('rs485-2', 'rs485-2-receive');
            }, 1000); // cập nhật mỗi giây

            function getADCValues() {
                fetch('/get-adc')
                    .then(response => response.json())
                    .then(data => {
                        document.querySelector("#adc1 .status-value").textContent = data.adc1;
                        document.querySelector("#adc2 .status-value").textContent = data.adc2;
                        document.querySelector("#adc3 .status-value").textContent = data.adc3;
                        document.querySelector("#adc4 .status-value").textContent = data.adc4;
                    })
                    .catch(err => console.error('Lỗi lấy ADC:', err));
            }
        </script>
</body>

</html>
)rawliteral";
