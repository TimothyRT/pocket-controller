extends Node


const PORT = 9080
const SAMPLING_RATE := 0.06  # in seconds

var ws_peer := WebSocketMultiplayerPeer.new()
var ws_connected := false

var connected_peers := []

var last_update_time := 0.0  # in seconds


func connect_ws(ip_address: String) -> bool:
	ws_peer.close()
	
	var conn_string = "ws://" + ip_address + ":" + str(PORT)
	var err = ws_peer.create_client(conn_string)
	if err != OK:
		print("[SOCKET] Failed to start WebSocket peer: %s" % err)
		return false
	else:
		ws_peer.peer_connected.connect(_on_peer_connected)
		ws_peer.peer_disconnected.connect(_on_peer_disconnected)
		return true


func _process(delta: float) -> void:
	ws_peer.poll()
	
	if last_update_time + delta < SAMPLING_RATE:
		last_update_time += delta
	else:  # more than SAMPLING_RATE seconds have passed
		send_sensor_data()
		last_update_time = delta - last_update_time


func _on_ip_button_pressed() -> void:
	var ip_address = %IPEdit.text
	ws_connected = connect_ws(ip_address)


func send_sensor_data() -> void:
	if ws_connected:
		var gyro: Vector3 = Input.get_gyroscope()
		var accel: Vector3 = Input.get_accelerometer()
		var mag: Vector3 = Input.get_magnetometer()
		
		var gyroJSON: String
		var accelJSON: String
		var magJSON: String
		if OS.has_feature("mobile"):
			gyroJSON = JSON.stringify({
				"x": gyro.x, "y": gyro.y, "z": gyro.z, "datetime": Datetime.now(), "sensor": "gyroscope"
			})
			accelJSON = JSON.stringify({
				"x": accel.x, "y": accel.y, "z": accel.z, "datetime": Datetime.now(), "sensor": "accelerometer"
			})
			magJSON = JSON.stringify({
				"x": mag.x, "y": mag.y, "z": mag.z, "datetime": Datetime.now(), "sensor": "magnetometer"
			})
		else:
			gyroJSON = JSON.stringify({
				"x": randi_range(3, 10), "y": randi_range(3, 10), "z": randi_range(3, 10), "datetime": Datetime.now(), "sensor": "gyroscope"
			})
			accelJSON = JSON.stringify({
				"x": randi_range(2, 8), "y": randi_range(2, 8), "z": randi_range(2, 8), "datetime": Datetime.now(), "sensor": "accelerometer"
			})
			magJSON = JSON.stringify({
				"x": randi_range(2, 4), "y": randi_range(2, 4), "z": randi_range(2, 4), "datetime": Datetime.now(), "sensor": "magnetometer"
			})
		
		print("connected_peers: ", str(connected_peers))
		if connected_peers.size() > 0:
			ws_peer.set_target_peer(1)
			ws_peer.put_packet(gyroJSON.to_utf8_buffer())
			ws_peer.put_packet(accelJSON.to_utf8_buffer())
			ws_peer.put_packet(magJSON.to_utf8_buffer())


func _on_peer_connected(id: int):
	print("Peer connected: ", id)
	connected_peers.append(id)


func _on_peer_disconnected(id: int):
	print("Peer disconnected: ", id)
	connected_peers.erase(id)
