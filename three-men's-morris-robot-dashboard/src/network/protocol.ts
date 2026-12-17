import type { CameraRobotPose, GameMode, GamePhase, RobotStatusType } from '../types';
// WebSocket Protocol Types and Packet Payloads for Raspberry Pi 5 & ESP32 Coordinator
// Three Men's Morris Autonomous Vehicle System

export type WSClientAction =
  | { type: 'hello' }
  | { type: 'join_game'; mode: GameMode; player_team: 1 | 2; first_player: 1 | 2; debug?: boolean }
  | { type: 'select_move'; player: 1 | 2; robot_id: number; from_node: number | null; to_node: number }
  | { type: 'debug_ai_move' }
  | { type: 'debug_move_robot'; robot_id: number; to_node: number }
  | { type: 'sync_board_from_camera' }
  | { type: 'reset_game' }
  | { type: 'ping' }
  | { type: 'emergency_stop' }
  | { type: 'calibrate_camera' }
  | { type: 'get_camera_roi'; sync_board?: boolean }
  | { type: 'set_team_color'; team: 1 | 2; r: number; g: number; b: number; brightness: number; hex?: string }
  | { type: 'set_team_colors'; team1?: string; team2?: string; brightness?: number }
  | { type: 'set_led'; robot_id: number; r: number; g: number; b: number; brightness?: number; hex?: string }
  | { type: 'set_simulation_mode'; enabled: boolean }
  | { type: 'hardware_check'; serial_device?: string };

export type WSServerEvent =
  | { type: 'hello_ack'; mode?: GameMode; player_team?: 1 | 2; first_player?: 1 | 2 }
  | { type: 'reset_game' }
  | {
      type: 'game_state';
      mode: GameMode;
      phase: GamePhase;
      current_player: 1 | 2;
      board: (number | null)[];
      turn_count: number;
      winner: 1 | 2 | null;
      winning_line: number[] | null;
      is_draw?: boolean;
      draw_reason?: string | null;
      camera_board?: (number | null)[];
      robot_poses?: Record<string, CameraRobotPose>;
      present_robot_ids?: number[];
      robots?: Array<{
        robot_id: number;
        team: 1 | 2;
        status: RobotStatusType;
        position: string;
        current_node: number | null;
        bay_id?: number;
        x_mm?: number | null;
        y_mm?: number | null;
        yaw_rad?: number | null;
      }>;
    }
  | {
      type: 'board_synced_from_camera';
      synced_count: number;
      synced_robots: {
        robot_id: number;
        team: 1 | 2;
        position: string;
        node_index: number | null;
        x_mm?: number | null;
        y_mm?: number | null;
        heading_deg?: number | null;
      }[];
      board: (number | null)[];
      phase?: GamePhase;
      camera_board?: (number | null)[];
      robot_poses?: Record<string, CameraRobotPose>;
      present_robot_ids?: number[];
      robots?: Array<{
        robot_id: number;
        team: 1 | 2;
        status: RobotStatusType;
        position: string;
        current_node: number | null;
        bay_id?: number;
        x_mm?: number | null;
        y_mm?: number | null;
        yaw_rad?: number | null;
      }>;
    }
  | {
      type: 'camera_roi_state';
      camera_online: boolean;
      calibrated: boolean;
      camera_board: (number | null)[];
      robot_poses: Record<string, CameraRobotPose>;
    }
  | {
      type: 'coordinator_packet';
      direction: 'TX' | 'RX';
      timestamp: string;
      raw: string;
      packet: Record<string, unknown>;
    }
  | {
      type: 'move_start';
      demo_phase?: 'pre_yield_steps' | 'primary_path' | 'post_restore_steps';
      robot_id: number;
      start: number | string;
      goal: number | string;
      path: (number | string)[];
      waypoints: { x: number; y: number; heading_mrad?: number; label?: string }[];
      duration_ms?: number;
    }
  | {
      type: 'robot_status';
      robot_id: number;
      status: RobotStatusType;
      position: string;
      move_id?: number;
      wp_index?: number;
      battery?: number;
      rssi_dbm?: number;
      speed_pwm?: number;
      x_mm?: number;
      y_mm?: number;
      yaw_rad?: number;
      heading_rad?: number;
      heading_mrad?: number;
      tick_A?: number;
      tick_B?: number;
    }
  | {
      type: 'waypoint_verified';
      robot_id: number;
      wp_index: number;
      wp_count: number;
      status: string;
      line_bits?: string | null;
      line_verified?: boolean | null;
      verified_by: 'camera' | 'camera+odom' | 'odom_only' | 'correcting' | 'failed';
      corrected?: boolean;
      target_x_mm: number;
      target_y_mm: number;
      x_mm?: number | null;
      y_mm?: number | null;
      cam_error_mm?: number | null;
      odom_error_mm?: number | null;
    }
  | {
      type: 'transit_warning';
      robot_id: number;
      message: string;
      deviation_mm?: number;
      silence_ms?: number;
      x_mm?: number;
      y_mm?: number;
    }
  | {
      type: 'move_complete';
      robot_id: number;
      goal: number | string;
      board: (number | null)[];
      auxiliary?: boolean;
    }
  | {
      type: 'game_over';
      winner: 1 | 2 | null;
      is_draw?: boolean;
      draw_reason?: string | null;
      winning_line: number[];
      board: (number | null)[];
      ai_learned?: boolean;
      losses_learned?: number;
    }
  | {
      type: 'evasion_step';
      action: 'clear_bay_entrance' | 'restore_blocking_robot' | 'push';
      robot_id: number;
      from_node: number;
      to_node: number;
    }
  | { type: 'fault'; robot_id?: number; message: string }
  | { type: 'pong' }
  | { type: 'camera_state'; status: 'calibrating' | 'online' | 'offline' }
  | {
      type: 'team_color_applied';
      team: 1 | 2;
      r: number;
      g: number;
      b: number;
      brightness: number;
      hex?: string;
      applied_robots?: number[];
    }
  | {
      type: 'led_applied';
      robot_id: number;
      r: number;
      g: number;
      b: number;
      brightness: number;
    }
  | {
      type: 'simulation_mode';
      enabled: boolean;
    }
  | {
      type: 'hardware_check_result';
      ready: boolean;
      simulation_mode: boolean;
      camera_online: boolean;
      camera_calibrated: boolean;
      missing_corners: number[];
      markers_seen: number[];
      camera_board?: (number | null)[];
      robot_poses?: Record<string, CameraRobotPose>;
      coordinator_connected: boolean;
      coordinator_device: string;
      coordinator_error: string | null;
      active_peers?: number;
      online_ids?: number[];
      missing_ids?: number[];
      robots: {
        robot_id: number;
        team: 1 | 2;
        espnow_ok: boolean;
        qr_seen: boolean;
        heading_deg: number | null;
      }[];
    }
  | {
      type: 'ai_thinking';
      player: 1 | 2;
      depth: number;
    }
  | {
      type: 'ai_decision';
      robot_id: number;
      from: number | null;
      to: number;
      depth?: number;
      eval_score: number;
      nodes_searched: number;
      calc_ms: number;
      used_experience?: boolean;
      losses_learned?: number;
    }
  | {
      type: 'astar_result';
      planner?: 'direct_edge' | 'astar';
      start: number;
      goal: number;
      path: number[];
      cost: number;
      explored_count: number;
      calc_ms: number;
    }
  | {
      type: 'system_telemetry';
      free_heap_kb: number;
      min_heap_kb: number;
      camera_fps: number;
      espnow_active_peers: number;
      core0_load: number;
      core1_load: number;
      camera_board?: (number | null)[];
      robot_poses?: Record<string, CameraRobotPose>;
    }
  | {
      type: 'system_info';
      free_heap?: number;
      active_peers?: number;
      total_robots?: number;
      online_ids?: number[];
      missing_ids?: number[];
    }
  | {
      type: 'camera_frame_metadata';
      board_detected: boolean;
      confidence: number;
      detected_pieces: { id: number; node: number }[];
    };
