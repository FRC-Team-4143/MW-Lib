package com.marswars.proxy_server;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;

import com.marswars.data_structures.ConcurrentFifoQueue;
import com.marswars.vision.MwVisionSim;

import com.marswars.logging.MwLog;
import org.littletonrobotics.junction.Logger;

import com.marswars.proxy_server.OdomPacket.OdometryData;
import com.marswars.proxy_server.PieceDetectionPacket.PieceDetectionData;
import com.marswars.proxy_server.StatesPacket.ModuleStatesData;
import com.marswars.proxy_server.TagSolutionPacket.TagSolutionData;
import com.marswars.proxy_server.TimesyncRequest.TimesyncRequestData;
import com.marswars.proxy_server.proto.EnvelopeProto;
import com.marswars.proxy_server.proto.MatchInfoProto;
import us.hebi.quickbuf.ProtoSource;
import java.io.IOException;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.SocketAddress;
import java.net.SocketException;
import java.net.SocketTimeoutException;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.OptionalInt;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Proxy server thread for handling UDP communication with external systems.
 * Receives and processes various packet types including odometry, module states,
 * AprilTag solutions, piece detections, and timesync requests.
 * Provides bidirectional communication capabilities on a single UDP port.
 * 
 * <h2>Multi-Client Support</h2>
 * The proxy server can handle multiple simultaneous clients (e.g., multiple vision coprocessors).
 * Each client is tracked independently with its own connection monitoring and alerts.
 * Data from all clients is merged into shared queues, accessible via the getter methods.
 * <p>
 * Use {@link #broadcastData(byte[])} to send data to all connected clients, or 
 * {@link #sendDataToClient(byte[], SocketAddress)} to send to a specific client.
 * The legacy {@link #sendData(byte[])} method sends to the most recent client for 
 * backward compatibility.
 * 
 * <h2>Connection Monitoring</h2>
 * The proxy server automatically monitors the connection to each client and publishes
 * individual WPILib Alerts when connections are lost. Connection is considered lost if no
 * packets are received within the timeout period (1 second by default). A debouncer
 * is used to prevent alert flapping during intermittent connectivity issues.
 * <p>
 * Use {@link #isConnected()} to check if any client is connected,
 * {@link #getConnectedClientCount()} to get the number of active clients, and
 * {@link #getTimeSinceLastPacket()} to get time since last received packet from any client.
 * 
 * <h2>Camera Tracking</h2>
 * The proxy server tracks individual cameras by their serial number (extracted from vision packets).
 * Each camera gets its own connection monitoring and alert that includes both the camera serial
 * and the client it's connected to for easy debugging. Cameras are considered disconnected if no
 * vision packets (tag solutions or piece detections) are received within 2 seconds.
 * <p>
 * Use {@link #getConnectedCameraCount()} to get the number of active cameras,
 * {@link #getCameraSerials()} to list all tracked cameras, and
 * {@link #isCameraConnected(String)} to check if a specific camera is connected.
 * 
 * <h2>PhotonVision Simulation Support</h2>
 * In simulation mode, this class can use PhotonVision simulation to generate 
 * simulated vision data that populates the tagSolutions queue, allowing you to 
 * test vision-based robot code without a physical robot or vision coprocessor.
 * 
 * <h3>Usage Example:</h3>
 * <pre>{@code
 * // In your robot initialization (Robot.java or subsystem)
 * ProxyServerThread proxyServer = ProxyServerThread.getInstance();
 * 
 * // Check connection status for multiple clients
 * int connectedClients = proxyServer.getConnectedClientCount();
 * System.out.println("Connected clients: " + connectedClients);
 * 
 * // Get all client addresses
 * List<SocketAddress> clients = proxyServer.getClientAddresses();
 * 
 * // Broadcast data to all connected clients
 * byte[] customData = new byte[]{1, 2, 3};
 * int sentCount = proxyServer.broadcastData(customData);
 * System.out.println("Sent to " + sentCount + " clients");
 * 
 * // Initialize vision simulation (only in simulation mode)
 * if (RobotBase.isSimulation()) {
 *     // Load the field layout
 *     AprilTagFieldLayout fieldLayout = AprilTagFieldLayout.loadField(
 *         AprilTagFields.k2025Reefscape
 *     );
 *     MwVisionSimulation visionSim = proxyServer.initializeVisionSimulation(fieldLayout);
 *     
 *     // Add default cameras (front, left, right, back)
 *     visionSim.addDefaultCameras();
 *     
 *     // Or add a custom camera
 *     // Camera mounted 0.5m forward, 0.3m up, angled 15 degrees down
 *     Transform3d robotToCamera = new Transform3d(
 *         new Translation3d(0.5, 0, 0.3),
 *         new Rotation3d(0, Math.toRadians(-15), 0)
 *     );
 *     visionSim.addCamera("simCamera", robotToCamera);
 * }
 * 
 * // In your periodic method, update with current robot pose
 * if (RobotBase.isSimulation()) {
 *     Pose2d currentPose = drivetrain.getPose(); // Get from your drivetrain
 *     proxyServer.updateVisionSimulation(currentPose);
 * }
 * 
 * // Vision data will now be available via getLatestTagSolutions()
 * List<TagSolutionData> solutions = proxyServer.getLatestTagSolutions();
 * }</pre>
 * 
 * @see com.marswars.vision.MwVisionSim
 * @see TagSolutionPacket.TagSolutionData
 */
public class ProxyServerThread extends Thread {

    // Data packet queues for storing received information
    private final ConcurrentFifoQueue<OdometryData> odometry_readings_ = new ConcurrentFifoQueue<>(20);
    private final ConcurrentFifoQueue<ModuleStatesData> module_states_readings_ = new ConcurrentFifoQueue<>(20);
    private final ConcurrentFifoQueue<TagSolutionData> tag_solutions_ = new ConcurrentFifoQueue<>(20);
    private final ConcurrentFifoQueue<PieceDetectionData> piece_detections_ = new ConcurrentFifoQueue<>(20);
    private final TagSolutionsInputsAutoLogged tag_solutions_inputs_ = new TagSolutionsInputsAutoLogged();

    // Socket Config
    private final int PORT = 5809; // local port to bind server
    private DatagramSocket socket_ = null;
    private final int TIMEOUT = 1; // Server receive blocking timeout

    // Wire format: one EnvelopeProto.Envelope per datagram, reused across receives so parsing
    // doesn't allocate. Envelopes are far smaller than one Ethernet frame.
    private static final int PROTOCOL_VERSION = EnvelopeProto.ProtocolVersion.PROTOCOL_VERSION_CURRENT.getNumber();
    private final byte[] receive_buffer_ = new byte[1500];
    private final ProtoSource receive_source_ = ProtoSource.newArraySource();
    private final EnvelopeProto.Envelope receive_envelope_ = EnvelopeProto.Envelope.newInstance();
    
    // Multi-client connection tracking
    private static final double CONNECTION_TIMEOUT_SECONDS = 5.0; // Consider disconnected after 5 seconds
    private final Map<String, ClientConnection> clients_ = new ConcurrentHashMap<>();
    private SocketAddress last_client_address_ = null; // For backward compatibility with sendData()
    
    // Initial connection tracking
    private boolean has_ever_connected_ = false; // Track if any client has ever connected
    private final Alert no_clients_alert_ = new Alert("Proxy Server: No clients connected", AlertType.kError);
    
    /**
     * Tracks connection state for an individual client
     */
    private static class ClientConnection {
        final SocketAddress address;
        final String name; // For logging and alert purposes
        double last_packet_time;
        final Debouncer debouncer;
        boolean connected;
        final Alert alert;
        final Alert no_cameras_alert;
        boolean has_camera_ever_connected; // Track if this client has ever had a camera
        
        ClientConnection(SocketAddress address) {
            this.address = address;
            this.last_packet_time = Timer.getFPGATimestamp();
            this.debouncer = new Debouncer(0.5, Debouncer.DebounceType.kBoth);
            this.connected = true; // Start as connected when first packet received
            // Create alert with client-specific name. strip just the address for readability (e.g. "
            this.name = address.toString().replaceAll("[/:]", "_"); // Sanitize for logging
            this.alert = new Alert("Proxy Server: Lost connection to " + name, AlertType.kError);
            this.no_cameras_alert = new Alert("Proxy Server: No cameras from " + name, AlertType.kError);
            this.has_camera_ever_connected = false;
        }
        
        void updatePacketReceived(String payload) {
            this.last_packet_time = Timer.getFPGATimestamp();
            MwLog.log("/Proxy/"+name + "/LastPacketTime", last_packet_time);
            MwLog.log("/Proxy/"+name + "/LastPacket", payload);
        }
        
        void updateConnectionStatus() {
            double current_time = Timer.getFPGATimestamp();
            double time_since_last_packet = current_time - last_packet_time;
            boolean is_receiving = time_since_last_packet < CONNECTION_TIMEOUT_SECONDS;
            connected = debouncer.calculate(is_receiving);
            alert.set(!connected);
        }
    }
    
    // Camera connection tracking (per camera serial number)
    private static final double CAMERA_TIMEOUT_SECONDS = 2.0; // Consider camera disconnected after 2 seconds
    private final Map<String, CameraConnection> cameras_ = new ConcurrentHashMap<>();
    
    /**
     * Tracks connection state for an individual camera (identified by serial number)
     */
    private static class CameraConnection {
        final String cameraSerial;
        final String clientKey; // Which client this camera is connected to
        double last_packet_time;
        final Debouncer debouncer;
        boolean connected;
        final Alert alert;
        
        CameraConnection(String cameraSerial, String clientKey, String clientName) {
            this.cameraSerial = cameraSerial;
            this.clientKey = clientKey;
            this.last_packet_time = Timer.getFPGATimestamp();
            this.debouncer = new Debouncer(0.5, Debouncer.DebounceType.kBoth);
            this.connected = true; // Start as connected when first packet received
            // Create alert with camera-specific name including client for debugging
            this.alert = new Alert("Proxy Server: Lost camera '" + cameraSerial + 
                                 "' from client " + clientName, AlertType.kError);
        }
        
        void updatePacketReceived() {
            this.last_packet_time = Timer.getFPGATimestamp();
            MwLog.log("/Proxy/Camera/" + cameraSerial + "/LastPacketTime", last_packet_time);
        }
        
        void updateConnectionStatus() {
            double current_time = Timer.getFPGATimestamp();
            double time_since_last_packet = current_time - last_packet_time;
            boolean is_receiving = time_since_last_packet < CAMERA_TIMEOUT_SECONDS;
            connected = debouncer.calculate(is_receiving);
            alert.set(!connected);
        }
    }
    
    // Vision simulation (only used in simulation mode)
    private MwVisionSim visionSim = null;

    // Singleton instance
    private static ProxyServerThread instance_ = null;

    /**
     * Gets the singleton instance of the ProxyServerThread.
     *
     * @return the ProxyServerThread instance
     */
    public static ProxyServerThread getInstance() {
        if (instance_ == null) {
            instance_ = new ProxyServerThread();
            instance_.start();
        }
        return instance_;
    }

    @Override
    public void start(){
        if (MwLog.isReplay()) return;
        instance_.configureServer();
        super.start();
    }

    @Override
    public void run(){
        while (true) {
            try {
                updateData();
                updateConnectionStatus();
            } catch (Exception e) {
                System.err.println("ProxyServerThread encountered an error: " + e.getMessage());
                e.printStackTrace();
                
                // Try to recover by reconfiguring the server
                System.err.println("Attempting to recover ProxyServerThread...");
                try {
                    if (socket_ != null && !socket_.isClosed()) {
                        socket_.close();
                    }
                    Thread.sleep(100); // Brief pause before retry
                    configureServer();
                    System.err.println("ProxyServerThread recovered successfully");
                } catch (Exception recoveryError) {
                    System.err.println("Failed to recover ProxyServerThread: " + recoveryError.getMessage());
                    recoveryError.printStackTrace();
                    // Continue anyway - will retry on next iteration
                }
            }
        }
    }

    /**
     * Binds the server socket to the set port to begin communication. This must be called once
     * before you can attempt to {@link #updateData()}.
     *
     * @return true: server configured successfully | false: configuration error occurred.
     * @throws SocketException if the socket could not be opened, or the socket could not bind to
     *     the specified local port.
     */
    public boolean configureServer() {
        // check if socket is already bound
        if (socket_ == null || !socket_.isBound()) {
            try {
                socket_ = new DatagramSocket(PORT);
                // set receive blocking timeout (ms)
                socket_.setSoTimeout(TIMEOUT);
            } catch (SocketException e) {
                e.printStackTrace();
                return false;
            }
            // socket configured successfully
            return true;
        }
        // socket already configured
        return true;
    }

    /**
     * Server attempts to receive data from bound socket and parse the incoming packet. This method
     * is called periodically to continuously update internal members. Ensure {@link
     * #configureServer()}
     *
     * @return true: packet successfully received | false: receive error occurred.
     * @throws SocketTimeoutException if socket receive timed out to avoid blocking.
     * @throws IOException if I/O error occurs.
     */
    private boolean updateData() {

        try {
            // create a packet to receive the data
            DatagramPacket packet = new DatagramPacket(receive_buffer_, receive_buffer_.length);

            // receive the data in byte buffer
            socket_.receive(packet);
            
            // Track client connection
            SocketAddress client_address = packet.getSocketAddress();
            last_client_address_ = client_address; // For backward compatibility with sendData()
            String client_key = client_address.toString();
            
            // Mark that we've had at least one client connection
            if (!has_ever_connected_) {
                has_ever_connected_ = true;
            }

            // Each datagram is one envelope; parse it into the reused instance
            receive_source_.setInput(receive_buffer_, 0, packet.getLength());
            try {
                parseEnvelope(receive_envelope_, receive_source_);
            } catch (IOException e) {
                MwLog.log("/Proxy/DroppedPacket", "malformed envelope from " + client_key);
                return false;
            }
            if (receive_envelope_.getProtocolVersion() != PROTOCOL_VERSION) {
                MwLog.log("/Proxy/DroppedPacket", "protocol_version " + receive_envelope_.getProtocolVersion()
                        + " from " + client_key + " (expected " + PROTOCOL_VERSION + ")");
                return false;
            }
            
            // Get or create client connection tracker
            ClientConnection client = clients_.computeIfAbsent(client_key, 
                k -> new ClientConnection(client_address));

            // Determine packet type from the envelope's payload
            if (receive_envelope_.hasOdometry()) {
                odometry_readings_.add(OdomPacket.fromProto(receive_envelope_.getOdometry()));
            } else if (receive_envelope_.hasModuleStates()) {
                module_states_readings_.add(StatesPacket.fromProto(receive_envelope_.getModuleStates()));
            } else if (receive_envelope_.hasTagSolution()) {
                TagSolutionPacket.TagSolutionData tag_data =
                        TagSolutionPacket.fromProto(receive_envelope_.getTagSolution());
                tag_solutions_.add(tag_data);
                // Update camera connection tracking
                updateCameraConnection(tag_data.cameraSerial, client_key, client.name);
            } else if (receive_envelope_.hasPieceDetections()) {
                PieceDetectionPacket.PieceDetectionData piece_data =
                        PieceDetectionPacket.fromProto(receive_envelope_.getPieceDetections());
                piece_detections_.add(piece_data);
                // Update camera connection tracking
                updateCameraConnection(piece_data.cameraSerial, client_key, client.name);
            } else if (receive_envelope_.hasTimesyncRequest()) {
                // Update client connection status only for timesync requests
                client.updatePacketReceived("timesync_request");
                // Parse request and send response
                TimesyncRequestData timesync_request =
                        TimesyncRequest.fromProto(receive_envelope_.getTimesyncRequest());
                sendTimesyncResponse(timesync_request);
            } else {
                // Unknown or missing payload
                return false;
            }

        } catch (SocketTimeoutException e) {
            // Timeout occurred
            return false;
        } catch (IOException e) {
            e.printStackTrace();
            return false;
        }

        // packet was processed correctly
        return true;
    }

    /**
     * Parses one datagram into a reused envelope. Senders leave out fields that are 0, false or
     * empty, so the envelope has to go back to its defaults first. {@code clearQuick()} is not enough:
     * it only marks fields as absent, and their getters keep returning the last packet's values.
     *
     * @param envelope the envelope to overwrite
     * @param source the datagram's bytes
     * @throws IOException if the bytes are not a valid envelope
     */
    static void parseEnvelope(EnvelopeProto.Envelope envelope, ProtoSource source) throws IOException {
        envelope.clear().mergeFrom(source);
    }

    /**
     * Updates or creates camera connection tracking when vision packets are received.
     * 
     * @param cameraSerial the camera serial number/identifier
     * @param clientKey the key of the client that sent the packet
     * @param clientName the name of the client that sent the packet
     */
    private void updateCameraConnection(String cameraSerial, String clientKey, String clientName) {
        if (cameraSerial == null || cameraSerial.isEmpty()) {
            return; // Skip if no camera serial provided
        }
        
        // Get the client connection and mark that this client has had a camera
        ClientConnection client = clients_.get(clientKey);
        if (client != null && !client.has_camera_ever_connected) {
            client.has_camera_ever_connected = true;
        }
        
        // Get or create camera connection tracker
        CameraConnection camera = cameras_.computeIfAbsent(cameraSerial, 
            k -> new CameraConnection(cameraSerial, clientKey, clientName));
        camera.updatePacketReceived();
    }

    /**
     * Updates the connection status for all tracked clients and cameras.
     * Uses a debouncer to prevent alert flapping and sets a warning alert when
     * connection is lost. Should be called periodically from the run loop.
     */
    private void updateConnectionStatus() {
        // Update connection status for each client
        for (ClientConnection client : clients_.values()) {
            client.updateConnectionStatus();
            
            // Update per-client "no cameras" alert
            // Show alert only if this client has connected but has never had any cameras
            // Once a camera connects to this client, switch to per-camera disconnection alerts
            String client_key = client.address.toString();
            boolean has_any_camera = cameras_.values().stream()
                .anyMatch(cam -> cam.clientKey.equals(client_key) && cam.connected);
            
            // Show "no cameras" alert if:
            // 1. Client is connected
            // 2. Client has never had a camera
            // 3. Client currently has no connected cameras
            client.no_cameras_alert.set(client.connected && !client.has_camera_ever_connected && !has_any_camera);
        }
        
        // Update connection status for each camera
        for (CameraConnection camera : cameras_.values()) {
            camera.updateConnectionStatus();
        }
        
        // Show "no clients" alert only if no client has ever connected
        // Once a client connects, switch to per-client disconnection alerts
        no_clients_alert_.set(!has_ever_connected_ && clients_.isEmpty());
    }

    /**
     * Checks if the proxy server currently has an active connection to any client.
     * 
     * @return true if at least one client is connected, false if all connections lost
     */
    public boolean isConnected() {
        return clients_.values().stream().anyMatch(c -> c.connected);
    }

    /**
     * Gets the number of currently connected clients.
     * 
     * @return number of clients with active connections
     */
    public int getConnectedClientCount() {
        return (int) clients_.values().stream().filter(c -> c.connected).count();
    }

    /**
     * Gets a list of all tracked client addresses (both connected and disconnected).
     * 
     * @return list of client socket addresses
     */
    public List<SocketAddress> getClientAddresses() {
        return new ArrayList<>(clients_.values().stream()
            .map(c -> c.address)
            .toList());
    }

    /**
     * Gets the time elapsed since the last packet was received from any client.
     * 
     * @return seconds since last packet from any client, or Double.MAX_VALUE if no clients
     */
    public double getTimeSinceLastPacket() {
        return clients_.values().stream()
            .mapToDouble(c -> Timer.getFPGATimestamp() - c.last_packet_time)
            .min()
            .orElse(Double.MAX_VALUE);
    }

    /**
     * Gets the number of currently connected cameras.
     * 
     * @return number of cameras with active connections
     */
    public int getConnectedCameraCount() {
        return (int) cameras_.values().stream().filter(c -> c.connected).count();
    }

    /**
     * Gets a list of all tracked camera serial numbers (both connected and disconnected).
     * 
     * @return list of camera serial numbers
     */
    public List<String> getCameraSerials() {
        return new ArrayList<>(cameras_.keySet());
    }

    /**
     * Checks if a specific camera is currently connected.
     * 
     * @param cameraSerial the camera serial number to check
     * @return true if the camera is connected, false otherwise
     */
    public boolean isCameraConnected(String cameraSerial) {
        CameraConnection camera = cameras_.get(cameraSerial);
        return camera != null && camera.connected;
    }

    /**
     * Gets the time elapsed since the last packet was received from a specific camera.
     * 
     * @param cameraSerial the camera serial number
     * @return seconds since last packet from the camera, or Double.MAX_VALUE if camera not found
     */
    public double getTimeSinceLastCameraPacket(String cameraSerial) {
        CameraConnection camera = cameras_.get(cameraSerial);
        if (camera == null) {
            return Double.MAX_VALUE;
        }
        return Timer.getFPGATimestamp() - camera.last_packet_time;
    }

    /**
     * Sends data back to the last connected client on the same port.
     * For multi-client support, use {@link #sendDataToClient(byte[], SocketAddress)} instead.
     * 
     * @param buffer the byte array to send
     * @return true if data was sent successfully, false if there was an error
     */
    public boolean sendData(byte[] buffer) {
        if (socket_ == null || !socket_.isBound()) {
            System.err.println("Socket not configured. Call configureServer() first.");
            return false;
        }
        
        if (last_client_address_ == null) {
            System.err.println("No client address available. Must receive data first.");
            return false;
        }
        
        return sendDataToClient(buffer, last_client_address_);
    }

    /**
     * Sends data to a specific client address.
     * 
     * @param buffer the byte array to send
     * @param clientAddress the destination client address
     * @return true if data was sent successfully, false if there was an error
     */
    public boolean sendDataToClient(byte[] buffer, SocketAddress client_address) {
        if (socket_ == null || !socket_.isBound()) {
            System.err.println("Socket not configured. Call configureServer() first.");
            return false;
        }
        
        if (client_address == null) {
            System.err.println("Client address cannot be null.");
            return false;
        }
        
        try {
            DatagramPacket packet = new DatagramPacket(buffer, buffer.length, client_address);
            socket_.send(packet);
            return true;
        } catch (IOException e) {
            e.printStackTrace();
            return false;
        }
    }

    /**
     * Broadcasts data to all currently connected clients.
     * 
     * @param buffer the byte array to send
     * @return number of clients successfully sent to
     */
    public int broadcastData(byte[] buffer) {
        int success_count = 0;
        for (ClientConnection client : clients_.values()) {
            if (client.connected && sendDataToClient(buffer, client.address)) {
                success_count++;
            }
        }
        return success_count;
    }

    /**
     * Gets the current robot pose, velocity, and variance data from odometry readings.
     * Data is updated by calling {@link #updateData()} periodically.
     *
     * @return list of recent {@link OdometryData} from chassis proxy
     */
    public List<OdometryData> getLatestOdometryReadings() {
        return odometry_readings_.toList();
    }

    /**
     * Gets the current robot module states information.
     * States are updated by calling {@link #updateData()} periodically.
     *
     * @return list of recent {@link ModuleStatesData} containing swerve module information
     */
    public List<ModuleStatesData> getLatestModuleStatesReadings() {
        return module_states_readings_.toList();
    }

    /**
     * Gets the current robot module states as individual SwerveModuleState arrays.
     * This is a convenience method that extracts the module states arrays from the data objects.
     * 
     * @return list of SwerveModuleState arrays (for backward compatibility)
     */
    public List<SwerveModuleState[]> getLatestModuleStatesArrays() {
        List<SwerveModuleState[]> module_states_arrays = new ArrayList<>();
        for (ModuleStatesData states_data : module_states_readings_.toList()) {
            module_states_arrays.add(states_data.moduleStates);
        }
        return module_states_arrays;
    }

    /**
     * Gets the current AprilTag solution information.
     * Solutions are updated by calling {@link #updateData()} periodically.
     *
     * @return list of recent {@link TagSolutionData} with pose estimates and detected tag IDs
     */
    public List<TagSolutionData> getLatestTagSolutions() {
        if (!MwLog.isReplay()) {
            List<TagSolutionData> solutions = tag_solutions_.toList();
            int n = solutions.size();

            double[] timestamps = new double[n];
            Pose2d[] poses = new Pose2d[n];
            String[] cameraSerials = new String[n];
            int[] tagIdCounts = new int[n];
            int totalTags = 0;
            for (TagSolutionData s : solutions) totalTags += s.detectedIds.size();
            int[] tagIds = new int[totalTags];

            int tagIdx = 0;
            for (int i = 0; i < n; i++) {
                TagSolutionData s = solutions.get(i);
                timestamps[i] = s.timestamp.getSeconds();
                poses[i] = s.pose;
                cameraSerials[i] = s.cameraSerial != null ? s.cameraSerial : "";
                tagIdCounts[i] = s.detectedIds.size();
                for (int id : s.detectedIds) {
                    tagIds[tagIdx++] = id;
                }
            }

            tag_solutions_inputs_.timestamps = timestamps;
            tag_solutions_inputs_.poses = poses;
            tag_solutions_inputs_.cameraSerials = cameraSerials;
            tag_solutions_inputs_.tagIdCounts = tagIdCounts;
            tag_solutions_inputs_.tagIds = tagIds;
        }

        Logger.processInputs("Proxy/TagSolutions", tag_solutions_inputs_);

        int n = tag_solutions_inputs_.timestamps.length;
        List<TagSolutionData> result = new ArrayList<>(n);
        int tagIdx = 0;
        for (int i = 0; i < n; i++) {
            double ts = tag_solutions_inputs_.timestamps[i];
            int secs = (int) ts;
            int nsecs = (int) ((ts - secs) * 1_000_000_000);
            ArrayList<Integer> ids = new ArrayList<>(tag_solutions_inputs_.tagIdCounts[i]);
            for (int j = 0; j < tag_solutions_inputs_.tagIdCounts[i]; j++) {
                ids.add(tag_solutions_inputs_.tagIds[tagIdx++]);
            }
            result.add(new TagSolutionData(
                    tag_solutions_inputs_.poses[i],
                    ids,
                    new Packet.Timestamp(secs, nsecs),
                    tag_solutions_inputs_.cameraSerials[i]));
        }
        return result;
    }   
    
    /**
     * Gets the current detected game pieces information.
     * Detections are updated by calling {@link #updateData()} periodically.
     *
     * @return list of recent {@link PieceDetectionData} with piece detection information
     */
    public List<PieceDetectionData> getLatestPieceDetections() {
        return piece_detections_.toList();
    }

    /**
     * Sends snapshot trigger packet for log location flagging
     *
     * @param tag_name flag name to record in log
     * @return true if packet was sent successfully, false otherwise
     */
    public boolean snapshot(String tag_name) {
        return snapshot(tag_name, true);
    }

    /**
     * Starts or stops a named log snapshot on the coprocessor
     *
     * @param tag_name flag name to record in log
     * @param start true to start the snapshot, false to stop it
     * @return true if packet was sent successfully, false otherwise
     */
    public boolean snapshot(String tag_name, boolean start) {
        EnvelopeProto.Envelope envelope = newEnvelope();
        envelope.getMutableAutoSnapshot()
                .setEventName(tag_name)
                .setStart(start);
        return sendData(envelope.toByteArray());
    }

    /** 
     * Sends match data packet for log name syncing 
     * 
     * @return true if packet was sent successfully, false otherwise
     */
    public boolean syncMatchData() {
        EnvelopeProto.Envelope envelope = newEnvelope();
        envelope.getMutableMatchInfo()
                .setMatchNum(DriverStation.getMatchNumber())
                .setMatchType(serializeMatchType())
                .setStation(serializeAllianceStation())
                .setEventName(DriverStation.getEventName());
        return sendData(envelope.toByteArray());
    }

    /**
     * @return an envelope stamped with this build's protocol version, ready for a payload
     */
    private static EnvelopeProto.Envelope newEnvelope() {
        return EnvelopeProto.Envelope.newInstance().setProtocolVersion(PROTOCOL_VERSION);
    }

    /**
     * Sends a timesync response back to the client with current server timestamps.
     * Follows the TimesyncResponseData structure for precise timing coordination.
     * 
     * @param request the parsed timesync request data
     * @return true if response was sent successfully, false otherwise
     */
    private boolean sendTimesyncResponse(TimesyncRequestData request) {
        // Create structured response with current server timestamps
        TimesyncResponse.TimesyncResponseData response = TimesyncResponse.createResponse(request);
        
        // Serialize and send response
        byte[] response_buffer = TimesyncResponse.serialize(response);
        return sendData(response_buffer);
    }

    /**
     * Gets the last client address that sent data to the server.
     * For multi-client tracking, use {@link #getClientAddresses()} instead.
     * 
     * @return SocketAddress of the last client that sent data, null if no client has connected
     */
    public SocketAddress getClientAddress() {
        return last_client_address_;
    }

    /**
     * Checks if the server has any active client connections.
     * 
     * @return true if at least one client is connected
     */
    public boolean hasClientConnection() {
        return !clients_.isEmpty();
    }

    /**
     * Converts {@link DriverStation#getMatchType()} to its protobuf form
     *
     * @return the current match type
     */
    private MatchInfoProto.MatchType serializeMatchType() {
        switch (DriverStation.getMatchType()) {
            case Practice:
                return MatchInfoProto.MatchType.MATCH_TYPE_PRACTICE;
            case Qualification:
                return MatchInfoProto.MatchType.MATCH_TYPE_QUALIFICATION;
            case Elimination:
                return MatchInfoProto.MatchType.MATCH_TYPE_ELIMINATION;
            case None:
            default:
                return MatchInfoProto.MatchType.MATCH_TYPE_NONE;
        }
    }

    /**
     * Converts the DriverStation location to its protobuf form {Blue1, Blue2, Blue3, Red1, Red2,
     * Red3}. Will return ALLIANCE_STATION_UNKNOWN if no DriverStation is present
     *
     * @return the current alliance station
     */
    private MatchInfoProto.AllianceStation serializeAllianceStation() {
        OptionalInt optional = DriverStation.getLocation();
        Optional<Alliance> alliance = DriverStation.getAlliance();
        if (optional.isPresent() && alliance.isPresent()) {
            int station = optional.getAsInt();
            // Blue stations are numbered {1, 2, 3} and red ones {4, 5, 6}
            int number = alliance.get() == Alliance.Blue ? station : station + 3;
            return MatchInfoProto.AllianceStation.forNumberOr(number,
                    MatchInfoProto.AllianceStation.ALLIANCE_STATION_UNKNOWN);
        } else {
            // Drivers Station Not Connected.
            // This should not occur since this will only be TeleOp Init
            return MatchInfoProto.AllianceStation.ALLIANCE_STATION_UNKNOWN;
        }
    }
    
    /**
     * Initializes vision simulation for generating simulated vision data.
     * This should be called in simulation mode to enable PhotonVision simulation.
     * Only works in simulation mode - does nothing on real robot.
     * 
     * @param fieldLayout the AprilTag field layout to use
     * @return the created MwVisionSimulation instance, or null if not in simulation
     */
    public MwVisionSim initializeVisionSimulation(AprilTagFieldLayout field_layout) {
        if (RobotBase.isSimulation() && visionSim == null) {
            visionSim = new MwVisionSim(field_layout);
            System.out.println("ProxyServerThread: Vision simulation initialized");
        }
        return visionSim;
    }
    
    /**
     * Updates the vision simulation with the current robot pose and generates vision data.
     * This should be called periodically with the simulated robot pose.
     * The generated vision data is automatically added to the tagSolutions queue.
     * Only works in simulation mode - does nothing on real robot.
     * 
     * @param robotPose the current simulated robot pose
     */
    public void updateVisionSimulation(Pose2d robot_pose) {
        if (!RobotBase.isSimulation() || visionSim == null) {
            return;
        }
        
        // Update the vision system with current robot pose
        visionSim.update(robot_pose);
        
        // Get generated tag solutions and add them to the queue
        List<TagSolutionData> simulated_solutions = visionSim.getTagSolutions(robot_pose);
        for (TagSolutionData solution : simulated_solutions) {
            tag_solutions_.add(solution);
        }
    }
}
