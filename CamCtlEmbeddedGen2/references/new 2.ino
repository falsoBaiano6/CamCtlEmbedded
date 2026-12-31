void processCommand(const char* buf, uint8_t len) {
  if (len < 2) return;   // minimum: CamId + command

  // --- Byte 0: camera ID ---
  char camChar = buf[0];
  int8_t camIdx = -1;

  if      (camChar == cam1Id) camIdx = 0;
  else if (camChar == cam2Id) camIdx = 1;
  else if (camChar == cam3Id) camIdx = 2;

  if (camIdx < 0 || camIdx >= NUM_CAMERAS) {
    if (isHost) Serial.println("ERR:CAMID");
    return;
  }

  // --- Byte 1: command character ---
  char cmd = buf[1];

  switch (cmd) {

    case CMD_PAN_LEFT:
      if (!isHost) break;
      if (zoomState == ZOOM_IDLE) {
        actuatePanTilt((uint8_t)camIdx, panLeftPin[camIdx]);
      }
      sendAckCmplt();
      break;

    case CMD_PAN_RIGHT:
      if (!isHost) break;
      if (zoomState == ZOOM_IDLE) {
        actuatePanTilt((uint8_t)camIdx, panRightPin[camIdx]);
      }
      sendAckCmplt();
      break;

    case CMD_TILT_UP:
      if (!isHost) break;
      if (zoomState == ZOOM_IDLE) {
        actuatePanTilt((uint8_t)camIdx, tiltUpPin[camIdx]);
      }
      sendAckCmplt();
      break;

    case CMD_TILT_DOWN:
      if (!isHost) break;
      if (zoomState == ZOOM_IDLE) {
        actuatePanTilt((uint8_t)camIdx, tiltDownPin[camIdx]);
      }
      sendAckCmplt();
      break;

    case CMD_PAN_STOP:
      if (!isHost) break;
      if (zoomState == ZOOM_IDLE) {
        releasePanTilt((uint8_t)camIdx);
      }
      zoomIdle();
      sendAckCmplt();
      break;

    case CMD_ZOOM:
    case CMD_ZOOM_STOP: {
      const CameraZoomConfig& cfg = zoomConfig[camIdx];

      if (isHost) {
        if (cfg.node == ZOOM_SATELLITE) {
          forwardFrameToSatellite(buf, len);
          break;
        }
        if (cfg.node == ZOOM_NONE || cfg.lancPort == LANC_PORT_NONE) {
          sendAckCmplt(); // NOOP acknowledgment so PC handshake completes
          break;
        }
      } else {
        // Satellite Role: safety check that this camera is assigned to Satellite
        if (cfg.node != ZOOM_SATELLITE || cfg.lancPort == LANC_PORT_NONE) {
          sendAckCmplt();
          break;
        }
      }

      // Select symbolic physical LANC port (0 or 2) from the single config table
      selectLancChannel(cfg.lancPort);

      lancCmdReceived = true;
      processLancCmd(buf, len);

      if (cmd == CMD_ZOOM) {
        zoomStart();
      } else {
        zoomStop();
      }

      sendAckCmplt();
      break;
    }

    default:
      if (isHost) Serial.println("ERR:CMD");
      break;
  }
}