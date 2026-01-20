extends Node


const PORT = 9080
const SAMPLING_RATE := 0.06  # in seconds
const WINDOW_WIDTH := 10

var ws_peer := WebSocketMultiplayerPeer.new()
var ws_connected := false

var connected_peers := []

var last_update_time := 0.0  # in seconds

var madgwick = Madgwick.new(null, null, null, 60.0)
var data_dict = {
	"gyro_x": [],
	"gyro_y": [],
	"gyro_z": [],
	"acc_x": [],
	"acc_y": [],
	"acc_z": [],
	"mag_x": [],
	"mag_y": [],
	"mag_z": [],
	"ahrs_x": [],
	"ahrs_y": [],
	"ahrs_z": [],
	"ahrs_w": [],
	"datetime": [],
	"gesture": []
}


func _init() -> void:
	madgwick.Q = Convert.quaternion_to_ndarray(Quaternion.IDENTITY)


func _physics_process(_delta: float) -> void:
	var t0 = Time.get_ticks_usec()
	
	var gyro: Vector3
	var acc: Vector3
	var mag: Vector3
	if OS.has_feature("mobile"):
		gyro = Input.get_gyroscope()
		acc = Input.get_accelerometer()
		mag = Input.get_magnetometer()
	else:
		gyro = Vector3(randf_range(-2.0, 2.0), randf_range(-2.0, 2.0), randf_range(-2.0, 2.0))
		acc = Vector3(randf_range(-2.0, 2.0), randf_range(-2.0, 2.0), randf_range(-2.0, 2.0))
		mag = Vector3(randf_range(-2.0, 2.0), randf_range(-2.0, 2.0), randf_range(-2.0, 2.0))
	data_dict["gyro_x"].append(gyro.x)
	data_dict["gyro_y"].append(gyro.y)
	data_dict["gyro_z"].append(gyro.z)
	data_dict["acc_x"].append(acc.x)
	data_dict["acc_y"].append(acc.y)
	data_dict["acc_z"].append(acc.z)
	data_dict["mag_x"].append(mag.x)
	data_dict["mag_y"].append(mag.y)
	data_dict["mag_z"].append(mag.z)
	
	madgwick.Q = madgwick.update_MARG(
		madgwick.Q,
		Convert.vec3_to_ndarray(gyro),
		Convert.vec3_to_ndarray(acc),
		Convert.vec3_to_ndarray(mag),
		1/60.0)
	var ahrs = Convert.ndarray_to_quaternion(madgwick.Q)
	data_dict["ahrs_x"].append(ahrs.x)
	data_dict["ahrs_y"].append(ahrs.y)
	data_dict["ahrs_z"].append(ahrs.z)
	data_dict["ahrs_w"].append(ahrs.w)
	
	data_dict["datetime"].append(Datetime.now(false))
	data_dict["gesture"].append(%GestureButton.is_pressed())
	
	var t1 = Time.get_ticks_usec()
	var elapsed_us = t1 - t0
	print("Physics process time:", elapsed_us, "µs")


func _process(_delta: float) -> void:
	var t0 = Time.get_ticks_usec()
	
	if len(data_dict["gesture"]) > WINDOW_WIDTH:
		ws_peer.poll()
		
		if connected_peers.size() > 0:
			ws_peer.set_target_peer(1)
			ws_peer.put_packet(JSON.stringify(data_dict).to_utf8_buffer())
			data_dict = {
				"gyro_x": [],
				"gyro_y": [],
				"gyro_z": [],
				"acc_x": [],
				"acc_y": [],
				"acc_z": [],
				"mag_x": [],
				"mag_y": [],
				"mag_z": [],
				"ahrs_x": [],
				"ahrs_y": [],
				"ahrs_z": [],
				"ahrs_w": [],
				"datetime": [],
				"gesture": []
			}
	
	var t1 = Time.get_ticks_usec()
	var elapsed_us = t1 - t0
	print("Process time:", elapsed_us, "µs")


func _on_ip_button_pressed() -> void:
	var ip_address = %IPEdit.text
	ws_connected = connect_ws(ip_address)


func _on_peer_connected(id: int):
	print("Peer connected: ", id)
	connected_peers.append(id)


func _on_peer_disconnected(id: int):
	print("Peer disconnected: ", id)
	connected_peers.erase(id)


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
