import React, { useState, useEffect } from 'react';
import {
  CameraRobotPose,
  CoordinatorPacketLog,
  SystemTelemetry,
  RobotInfo,
  GameEventLog,
  TeamColors,
} from '../types';
import { SystemStatusPanel } from '../components/SystemStatusPanel';
import { RobotStatusCard } from '../components/RobotStatusCard';
import { BOARD_NODES } from '../game/gameRules';
import { wsService } from '../network/websocket';
import { sound } from '../utils/sound';
import {
  ArrowLeft,
  Terminal,
  Activity,
  RefreshCw,
  Navigation,
  Camera,
  Layers,
  Radio,
  ArrowUpRight,
  ArrowDownLeft,
  Trash2,
  Copy,
  Check,
} from 'lucide-react';

async function copyTextToClipboard(text: string): Promise<boolean> {
  if (!text) return false;
  if (typeof navigator !== 'undefined' && navigator.clipboard && typeof navigator.clipboard.writeText === 'function') {
    try {
      await navigator.clipboard.writeText(text);
      return true;
    } catch {
      // Fallback sang textarea bên dưới nếu chạy qua HTTP LAN (không phải HTTPS/localhost)
    }
  }
  try {
    const textarea = document.createElement('textarea');
    textarea.value = text;
    textarea.setAttribute('readonly', '');
    textarea.style.position = 'fixed';
    textarea.style.top = '-9999px';
    textarea.style.left = '-9999px';
    textarea.style.opacity = '0';
    document.body.appendChild(textarea);
    textarea.focus();
    textarea.select();
    const ok = document.execCommand('copy');
    document.body.removeChild(textarea);
    return ok;
  } catch {
    return false;
  }
}

interface DashboardScreenProps {
  onBack: () => void;
  onPlayGame: () => void;
  teamColors?: TeamColors;
}

export const DashboardScreen: React.FC<DashboardScreenProps> = ({ onBack, onPlayGame, teamColors }) => {
  const [telemetry, setTelemetry] = useState<SystemTelemetry>(wsService.telemetry);
  const [eventLogs, setEventLogs] = useState<GameEventLog[]>([...wsService.eventLogs]);
  const [coordPackets, setCoordPackets] = useState<CoordinatorPacketLog[]>([...wsService.coordinatorPackets]);
  const [coordFilter, setCoordFilter] = useState<'ALL' | 'TX' | 'RX'>('ALL');
  const [copiedUart, setCopiedUart] = useState(false);
  const [copiedWs, setCopiedWs] = useState(false);
  const [activeTab, setActiveTab] = useState<'overview' | 'robots' | 'astar' | 'logs'>('overview');
  const [liveTeamColors, setLiveTeamColors] = useState<TeamColors>(
    teamColors || wsService.teamColors || { team1: '#00ffff', team2: '#f97316' },
  );

  // Trạng thái 9 ô bàn cờ thực tế từ Camera ArUco (ROI Mapping) — mặc định toàn bộ TRỐNG (null), tuyệt đối không dùng dữ liệu giả/cứng
  const [cameraBoard, setCameraBoard] = useState<(number | null)[]>(
    wsService.cameraBoard.length === 9 ? [...wsService.cameraBoard] : Array(9).fill(null),
  );
  const [cameraPoses, setCameraPoses] = useState<Record<string, CameraRobotPose>>({
    ...wsService.cameraRobotPoses,
  });

  // 6 Robots state — khởi tạo ở bãi đỗ (currentNode: null), cập nhật trực tiếp từ Camera ROI & ESP-NOW
  const [robots, setRobots] = useState<RobotInfo[]>([
    { id: 1, team: 1, name: 'Rover-01', status: 'idle', currentNode: null, targetNode: null, signalDbm: -42, macAddress: '70:4B:CA:6D:8F:AC', speedPwm: 180, firmwareVersion: 'v2.4' },
    { id: 2, team: 1, name: 'Rover-02', status: 'idle', currentNode: null, targetNode: null, signalDbm: -45, macAddress: 'A8:42:E3:4A:29:AC', speedPwm: 180, firmwareVersion: 'v2.4' },
    { id: 3, team: 1, name: 'Rover-03', status: 'idle', currentNode: null, targetNode: null, signalDbm: -39, macAddress: 'CC:DB:A7:2D:D6:4C', speedPwm: 180, firmwareVersion: 'v2.4' },
    { id: 4, team: 2, name: 'Rover-04', status: 'idle', currentNode: null, targetNode: null, signalDbm: -41, macAddress: 'F0:08:D1:7C:13:D8', speedPwm: 180, firmwareVersion: 'v2.4' },
    { id: 5, team: 2, name: 'Rover-05', status: 'idle', currentNode: null, targetNode: null, signalDbm: -44, macAddress: '04:83:08:59:43:6C', speedPwm: 180, firmwareVersion: 'v2.4' },
    { id: 6, team: 2, name: 'Rover-06', status: 'idle', currentNode: null, targetNode: null, signalDbm: -40, macAddress: 'B0:3F:D3:5B:44:60', speedPwm: 180, firmwareVersion: 'v2.4' },
  ]);

  const applyCameraSnapshot = (
    boardArr: (number | null)[] | undefined,
    posesMap: Record<string, CameraRobotPose> | undefined,
  ) => {
    if (Array.isArray(boardArr) && boardArr.length === 9) {
      setCameraBoard([...boardArr]);
      wsService.cameraBoard = [...boardArr];
    }
    if (posesMap) {
      setCameraPoses({ ...posesMap });
      wsService.cameraRobotPoses = { ...posesMap };
      setRobots((prev) =>
        prev.map((r) => {
          const p = posesMap[String(r.id)];
          if (!p) {
            return {
              ...r,
              currentNode: null,
              zoneLabel: `Bãi đỗ (${r.team === 1 ? 'T1' : 'T2'})`,
              headingDeg: null,
              xMm: null,
              yMm: null,
            };
          }
          const nodeIdx = typeof p.node_index === 'number' ? p.node_index : null;
          return {
            ...r,
            currentNode: nodeIdx,
            zoneLabel: p.node_name || p.zone || (nodeIdx !== null ? BOARD_NODES[nodeIdx]?.label : null),
            headingDeg: p.heading_deg ?? null,
            xMm: p.x_mm ?? null,
            yMm: p.y_mm ?? null,
          };
        }),
      );
    }
  };

  // Lắng nghe sự kiện WebSocket thời gian thực (camera_roi_state, coordinator_packet, team_color_applied, robot_status)
  useEffect(() => {
    const unsubscribe = wsService.subscribe((event) => {
      if (event.type === 'camera_roi_state') {
        applyCameraSnapshot(event.camera_board, event.robot_poses);
      } else if (
        event.type === 'game_state' ||
        event.type === 'hardware_check_result' ||
        event.type === 'system_telemetry'
      ) {
        if (event.camera_board || event.robot_poses) {
          applyCameraSnapshot(event.camera_board, event.robot_poses);
        }
        if (event.type === 'hardware_check_result') {
          setTelemetry({ ...wsService.telemetry });
        }
      } else if (event.type === 'coordinator_packet') {
        setCoordPackets([...wsService.coordinatorPackets]);
        setEventLogs([...wsService.eventLogs]);
      } else if (event.type === 'team_color_applied') {
        const hex =
          event.hex ||
          `#${event.r.toString(16).padStart(2, '0')}${event.g.toString(16).padStart(2, '0')}${event.b
            .toString(16)
            .padStart(2, '0')}`;
        setLiveTeamColors((prev) => (event.team === 1 ? { ...prev, team1: hex } : { ...prev, team2: hex }));
      } else if (event.type === 'robot_status') {
        setRobots((prev) =>
          prev.map((r) => {
            if (r.id !== event.robot_id) return r;
            const parsedNode = /^\d+$/.test(event.position) ? Number(event.position) : r.currentNode;
            const yawVal =
              typeof event.yaw_rad === 'number'
                ? event.yaw_rad
                : typeof event.heading_rad === 'number'
                ? event.heading_rad
                : r.yawRad;
            return {
              ...r,
              status: event.status,
              currentNode: event.position === 'BAY' ? null : parsedNode,
              battery: event.battery ?? r.battery,
              signalDbm: typeof event.rssi_dbm === 'number' && event.rssi_dbm !== -127 ? event.rssi_dbm : r.signalDbm,
              speedPwm: event.speed_pwm ?? r.speedPwm,
              xMm: typeof event.x_mm === 'number' ? event.x_mm : r.xMm,
              yMm: typeof event.y_mm === 'number' ? event.y_mm : r.yMm,
              yawRad: yawVal,
              headingDeg:
                typeof yawVal === 'number' ? Math.round(((yawVal * 180) / Math.PI + 90 + 360) % 360) : r.headingDeg,
            };
          }),
        );
      } else if (event.type === 'waypoint_verified') {
        setRobots((prev) =>
          prev.map((r) =>
            r.id === event.robot_id
              ? {
                  ...r,
                  lastVerifyStatus: event.status,
                  xMm: typeof event.x_mm === 'number' ? event.x_mm : r.xMm,
                  yMm: typeof event.y_mm === 'number' ? event.y_mm : r.yMm,
                }
              : r,
          ),
        );
        setEventLogs([...wsService.eventLogs]);
      } else if (event.type === 'transit_warning') {
        setEventLogs([...wsService.eventLogs]);
      } else if (event.type === 'system_info') {
        setTelemetry({ ...wsService.telemetry });
      }
    });

    // Yêu cầu Pi 3 gửi snapshot Camera ROI mới nhất nếu WS đang mở
    if (wsService.isConnected) {
      wsService.send({ type: 'get_camera_roi' });
    }

    return () => unsubscribe();
  }, []);

  // Định kỳ đồng bộ Telemetry, Logs và hỏi trực tiếp Camera Service HTTP (:8080/status) để cập nhật ROI thực tế
  useEffect(() => {
    const fetchCameraHttpStatus = async () => {
      const camBase = `http://${window.location.hostname || '127.0.0.1'}:8080`;
      try {
        const ctrl = new AbortController();
        const timer = setTimeout(() => ctrl.abort(), 900);
        const res = await fetch(`${camBase}/status`, { signal: ctrl.signal });
        clearTimeout(timer);
        if (res.ok) {
          const data = await res.json();
          if (Array.isArray(data.camera_board)) {
            applyCameraSnapshot(data.camera_board, data.robot_poses || {});
          }
        }
      } catch {
        // Camera service HTTP không bật trên máy local -> giữ trạng thái từ WebSocket
      }
    };

    fetchCameraHttpStatus();
    const interval = setInterval(() => {
      setTelemetry({ ...wsService.telemetry });
      setEventLogs([...wsService.eventLogs]);
      setCoordPackets([...wsService.coordinatorPackets]);
      setLiveTeamColors({ ...wsService.teamColors });
      fetchCameraHttpStatus();
    }, 1000);
    return () => clearInterval(interval);
  }, []);

  const toggleSimulation = (enabled: boolean) => {
    sound.playClick();
    wsService.setSimulationMode(enabled);
    setTelemetry({ ...wsService.telemetry });
  };

  const filteredCoordPackets = coordPackets.filter((pkt) =>
    coordFilter === 'ALL' ? true : pkt.direction === coordFilter,
  );

  return (
    <div className="min-h-screen bg-slate-950 text-slate-100 p-4 sm:p-6 select-none flex flex-col justify-between">
      {/* Top Header */}
      <header className="w-full max-w-7xl mx-auto flex items-center justify-between pb-4 border-b border-slate-900">
        <div className="flex items-center gap-3">
          <button
            id="dash-back-btn"
            onClick={() => {
              sound.playClick();
              onBack();
            }}
            className="p-2.5 rounded-2xl bg-slate-900 border border-slate-800 text-slate-300 hover:text-white flex items-center gap-1.5 text-xs font-bold transition-all active:scale-95"
          >
            <ArrowLeft className="w-4 h-4" />
            <span>MENU</span>
          </button>

          <div>
            <h1 className="text-xl sm:text-2xl font-black text-white flex items-center gap-2">
              <Activity className="w-6 h-6 text-cyan-400" />
              TECHNICAL MONITORING DASHBOARD
            </h1>
            <p className="text-xs text-slate-400 font-mono">
              Hệ thống giám sát phần cứng Raspberry Pi 3 (Bộ não) & ESP32 (Coordinator) & Cụm 6 Xe Tự Hành
            </p>
          </div>
        </div>

        {/* Quick action button to play game */}
        <button
          id="dash-play-game-btn"
          onClick={() => {
            sound.playClick();
            onPlayGame();
          }}
          className="px-4 py-2.5 rounded-2xl bg-gradient-to-r from-cyan-500 to-emerald-400 text-slate-950 font-bold text-xs shadow-md shadow-cyan-500/20 active:scale-95 transition-all"
        >
          VÀO BÀN CHƠI
        </button>
      </header>

      {/* Main Dashboard Body */}
      <main className="w-full max-w-7xl mx-auto my-4 flex-1 space-y-5">
        {/* System Hardware Status Component */}
        <SystemStatusPanel telemetry={telemetry} onToggleSimulation={toggleSimulation} />

        {/* Navigation Tabs for Technical Views */}
        <div className="flex items-center gap-2 border-b border-slate-800 pb-2">
          <button
            id="tab-overview"
            onClick={() => {
              sound.playClick();
              setActiveTab('overview');
            }}
            className={`px-4 py-2 rounded-2xl text-xs font-bold flex items-center gap-2 transition-all ${
              activeTab === 'overview'
                ? 'bg-cyan-500/20 border border-cyan-400 text-cyan-300 shadow-sm'
                : 'text-slate-400 hover:text-white'
            }`}
          >
            <Layers className="w-4 h-4" />
            TỔNG QUAN 6 XE & BÀN CỜ
          </button>

          <button
            id="tab-astar"
            onClick={() => {
              sound.playClick();
              setActiveTab('astar');
            }}
            className={`px-4 py-2 rounded-2xl text-xs font-bold flex items-center gap-2 transition-all ${
              activeTab === 'astar'
                ? 'bg-emerald-500/20 border border-emerald-400 text-emerald-300 shadow-sm'
                : 'text-slate-400 hover:text-white'
            }`}
          >
            <Navigation className="w-4 h-4" />
            LẬP ĐƯỜNG A* & THUẬT TOÁN
          </button>

          <button
            id="tab-logs"
            onClick={() => {
              sound.playClick();
              setActiveTab('logs');
            }}
            className={`px-4 py-2 rounded-2xl text-xs font-bold flex items-center gap-2 transition-all ${
              activeTab === 'logs'
                ? 'bg-amber-500/20 border border-amber-400 text-amber-300 shadow-sm'
                : 'text-slate-400 hover:text-white'
            }`}
          >
            <Terminal className="w-4 h-4" />
            WEBSOCKET TERMINAL & LOGS
            {coordPackets.length > 0 && (
              <span className="px-1.5 py-0.5 rounded-full bg-amber-400/20 text-amber-300 text-[10px] font-mono">
                {coordPackets.length}
              </span>
            )}
          </button>
        </div>

        {/* Tab 1: 6 Robots Status Cards Grid & Real Camera ROI Board Matrix */}
        {activeTab === 'overview' && (
          <div className="space-y-4 animate-in fade-in">
            <div className="flex items-center justify-between">
              <h3 className="font-bold text-sm text-slate-200 flex items-center gap-2">
                <span className="w-2.5 h-2.5 rounded-full bg-cyan-400" />
                TRẠNG THÁI 6 XE TỰ HÀNH (ESP-NOW STAR TOPOLOGY)
              </h3>
              <span className="text-xs text-slate-500 font-mono">Đồng bộ theo thời gian thực</span>
            </div>

            <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-3 gap-4">
              {robots.map((robot) => (
                <RobotStatusCard
                  key={robot.id}
                  robot={robot}
                  isActive={robot.status === 'moving'}
                  teamColor={robot.team === 1 ? liveTeamColors.team1 : liveTeamColors.team2}
                />
              ))}
            </div>

            {/* Real Camera ROI Board State Matrix (Yêu cầu 4) */}
            <div className="bg-slate-900/80 border border-slate-800 rounded-3xl p-5 mt-4">
              <div className="flex flex-wrap items-center justify-between gap-2 mb-3">
                <h4 className="font-bold text-xs text-slate-300 flex items-center gap-2">
                  <Camera className="w-4 h-4 text-pink-400" />
                  NHẬN DIỆN TRẠNG THÁI BÀN CỜ TỪ CAMERA (ROI MAPPING)
                </h4>
                <button
                  type="button"
                  onClick={() => {
                    sound.playClick();
                    wsService.send({ type: 'get_camera_roi', sync_board: true });
                  }}
                  className="px-2.5 py-1 rounded-xl bg-slate-800 hover:bg-slate-700 border border-slate-700 text-[11px] font-mono text-cyan-300 flex items-center gap-1.5 cursor-pointer"
                >
                  <RefreshCw className="w-3 h-3" />
                  Đồng bộ ROI từ Camera
                </button>
              </div>

              <div className="grid grid-cols-3 gap-3 max-w-md mx-auto text-center font-mono">
                {BOARD_NODES.map((node) => {
                  const detectedRobotId = cameraBoard[node.id] ?? null;
                  const detectedTeam = detectedRobotId !== null ? (detectedRobotId <= 3 ? 1 : 2) : null;
                  const pose = detectedRobotId !== null ? cameraPoses[String(detectedRobotId)] : null;
                  return (
                    <div
                      key={node.id}
                      className={`p-3 rounded-2xl border transition-all ${
                        detectedRobotId !== null
                          ? detectedTeam === 1
                            ? 'bg-cyan-950/40 border-cyan-400 text-cyan-300 shadow-md shadow-cyan-950/40'
                            : 'bg-orange-950/40 border-orange-400 text-orange-300 shadow-md shadow-orange-950/40'
                          : 'bg-slate-950/60 border-slate-800 text-slate-500'
                      }`}
                    >
                      <span className="text-[10px] block opacity-60">{node.label}</span>
                      <span className="text-xs font-bold block">
                        {detectedRobotId !== null ? `XE #${detectedRobotId}` : 'TRỐNG'}
                      </span>
                      {pose && pose.heading_deg !== null && (
                        <span className="text-[9px] text-slate-400 block mt-0.5">
                          ({Math.round(pose.x_mm ?? 0)},{Math.round(pose.y_mm ?? 0)})mm • {Math.round(pose.heading_deg)}°
                        </span>
                      )}
                    </div>
                  );
                })}
              </div>
            </div>
          </div>
        )}

        {/* Tab 2: Physical path planning */}
        {activeTab === 'astar' && (
          <div className="bg-slate-900/80 border border-slate-800 rounded-3xl p-6 space-y-4 animate-in fade-in">
            <div className="flex items-center justify-between">
              <div>
                <h3 className="font-bold text-base text-emerald-400 flex items-center gap-2">
                  <Navigation className="w-5 h-5" />
                  Lập Đường Di Chuyển Bám Vạch & Dọn Đường Hợp Tác (BFS Yielding)
                </h3>
                <p className="text-xs text-slate-400">
                  Mọi bước đi đều tuân thủ tuyệt đối các cạnh vạch đen vật lý; tự động dọn đường từng ô khi bị xe khác chắn.
                </p>
              </div>
            </div>

            <div className="grid grid-cols-1 md:grid-cols-3 gap-4 font-mono text-xs">
              <div className="bg-slate-950 p-4 rounded-2xl border border-slate-800">
                <span className="text-emerald-400 font-bold block mb-1">1. BÁM VẠCH LINE 100%</span>
                <p className="text-slate-300 text-[11px] leading-relaxed">
                  Xe dùng 5 mắt TCRT5000L nên chỉ đi theo các cạnh có vạch đen trong đồ thị ADJACENCY, không bao giờ cắt chéo qua khoảng trắng.
                </p>
              </div>

              <div className="bg-slate-950 p-4 rounded-2xl border border-slate-800">
                <span className="text-cyan-400 font-bold block mb-1">2. BFS DỌN ĐƯỜNG (YIELDING)</span>
                <p className="text-slate-300 text-[11px] leading-relaxed">
                  Khi hành lang bị chặn bởi 1 hoặc nhiều xe, BFS tìm nút đệm trống để xe chặn lùi nhường đường trước, sau đó khôi phục theo thứ tự LIFO.
                </p>
              </div>

              <div className="bg-slate-950 p-4 rounded-2xl border border-slate-800">
                <span className="text-amber-400 font-bold block mb-1">3. UART0 CH340 & ESP-NOW</span>
                <p className="text-slate-300 text-[11px] leading-relaxed">
                  Raspberry Pi 3 truyền JSON-Lines sạch qua UART0 (115200 8N1) xuống ESP32 Coordinator để điều phối ESP-NOW 2 chiều tới 6 xe.
                </p>
              </div>
            </div>

            {/* Pipeline Flow Visualization */}
            <div className="bg-slate-950/70 p-4 rounded-2xl border border-slate-800 flex flex-wrap items-center justify-between gap-3 text-xs font-mono">
              <div className="p-2.5 rounded-xl bg-slate-900 border border-slate-700 text-center flex-1 min-w-[120px]">
                <span className="text-slate-400 text-[10px] block">BƯỚC 1</span>
                <span className="text-pink-400 font-bold">CAMERA ROI</span>
              </div>
              <span>→</span>
              <div className="p-2.5 rounded-xl bg-slate-900 border border-slate-700 text-center flex-1 min-w-[120px]">
                <span className="text-slate-400 text-[10px] block">BƯỚC 2</span>
                <span className="text-orange-400 font-bold">MINIMAX AI</span>
              </div>
              <span>→</span>
              <div className="p-2.5 rounded-xl bg-slate-900 border border-slate-700 text-center flex-1 min-w-[120px]">
                <span className="text-slate-400 text-[10px] block">BƯỚC 3</span>
                <span className="text-emerald-400 font-bold">BFS LINE & YIELD</span>
              </div>
              <span>→</span>
              <div className="p-2.5 rounded-xl bg-slate-900 border border-slate-700 text-center flex-1 min-w-[120px]">
                <span className="text-slate-400 text-[10px] block">BƯỚC 4</span>
                <span className="text-cyan-400 font-bold">UART0 / ESP-NOW</span>
              </div>
              <span>→</span>
              <div className="p-2.5 rounded-xl bg-slate-900 border border-slate-700 text-center flex-1 min-w-[120px]">
                <span className="text-slate-400 text-[10px] block">BƯỚC 5</span>
                <span className="text-white font-bold">ROVER MOTOR</span>
              </div>
            </div>
          </div>
        )}

        {/* Tab 3: Real-time Coordinator UART0 Packets & WebSocket Terminal (Yêu cầu 7) */}
        {activeTab === 'logs' && (
          <div className="space-y-4 animate-in fade-in">
            {/* Panel 1: Gói tin giao tiếp trực tiếp Pi 3 <-> ESP32 Coordinator (UART0 JSON-Lines) */}
            <div className="bg-slate-900/90 border border-slate-800 rounded-3xl p-5 space-y-3">
              <div className="flex flex-wrap items-center justify-between gap-2">
                <div className="flex items-center gap-2">
                  <Radio className="w-5 h-5 text-cyan-400" />
                  <div>
                    <h3 className="font-bold text-sm text-slate-200">
                      GÓI TIN GIAO TIẾP COORDINATOR (UART0 CH340 • 115200 8N1 • JSON-LINES)
                    </h3>
                    <p className="text-[11px] text-slate-400 font-mono">
                      Giám sát trực tiếp các gói waypoint, set_led, ping, emergency_stop (TX) và ack, robot_status, system_info, fault (RX)
                    </p>
                  </div>
                </div>

                <div className="flex items-center gap-1.5 font-mono text-xs">
                  {(['ALL', 'TX', 'RX'] as const).map((f) => (
                    <button
                      key={f}
                      type="button"
                      onClick={() => setCoordFilter(f)}
                      className={`px-2.5 py-1 rounded-xl border text-[11px] font-bold transition-all cursor-pointer ${
                        coordFilter === f
                          ? 'bg-cyan-500/20 border-cyan-400 text-cyan-300'
                          : 'bg-slate-950 border-slate-800 text-slate-400 hover:text-white'
                      }`}
                    >
                      {f === 'ALL' ? `TẤT CẢ (${coordPackets.length})` : f}
                    </button>
                  ))}
                  <button
                    type="button"
                    onClick={async () => {
                      const lines = filteredCoordPackets.map((pkt) => {
                        const msgType = String((pkt.packet as any)?.type || 'json');
                        return `[${pkt.timestamp}] [${pkt.direction}] [${msgType}] ${pkt.raw}`;
                      });
                      const ok = await copyTextToClipboard(lines.join('\n'));
                      if (ok) {
                        setCopiedUart(true);
                        setTimeout(() => setCopiedUart(false), 2000);
                      }
                    }}
                    disabled={filteredCoordPackets.length === 0}
                    className={`px-2.5 py-1 rounded-xl border text-[11px] flex items-center gap-1 cursor-pointer ml-1 transition-all ${
                      copiedUart
                        ? 'bg-emerald-500/20 border-emerald-400 text-emerald-300 font-bold'
                        : 'bg-slate-800 hover:bg-slate-700 border-slate-700 text-cyan-300 disabled:opacity-40 disabled:cursor-not-allowed'
                    }`}
                  >
                    {copiedUart ? (
                      <>
                        <Check className="w-3 h-3" />
                        ✓ Đã copy
                      </>
                    ) : (
                      <>
                        <Copy className="w-3 h-3" />
                        Copy log UART
                      </>
                    )}
                  </button>
                  <button
                    type="button"
                    onClick={() => {
                      wsService.coordinatorPackets = [];
                      setCoordPackets([]);
                    }}
                    className="px-2.5 py-1 rounded-xl bg-slate-800 hover:bg-slate-700 text-slate-300 text-[11px] flex items-center gap-1 cursor-pointer"
                  >
                    <Trash2 className="w-3 h-3" />
                    Xóa gói UART
                  </button>
                </div>
              </div>

              <div className="bg-slate-950 rounded-2xl p-4 border border-slate-800/80 font-mono text-xs max-h-80 overflow-y-auto space-y-2">
                {filteredCoordPackets.length === 0 ? (
                  <div className="text-slate-500 py-4 text-center">
                    Chưa có gói tin UART0 Coordinator nào (hãy thử đổi màu LED đội, bấm kiểm tra phần cứng hoặc di chuyển xe)...
                  </div>
                ) : (
                  filteredCoordPackets.map((pkt) => {
                    const isTx = pkt.direction === 'TX';
                    const msgType = String((pkt.packet as any)?.type || 'json');
                    return (
                      <div
                        key={pkt.id}
                        className="flex items-start gap-2.5 leading-relaxed border-b border-slate-900/80 pb-1.5 last:border-0"
                      >
                        <span className="text-slate-500 text-[11px] shrink-0">[{pkt.timestamp}]</span>
                        <span
                          className={`px-2 py-0.5 rounded text-[10px] font-bold shrink-0 flex items-center gap-1 ${
                            isTx
                              ? 'bg-amber-500/20 text-amber-300 border border-amber-500/40'
                              : 'bg-emerald-500/20 text-emerald-300 border border-emerald-500/40'
                          }`}
                        >
                          {isTx ? <ArrowUpRight className="w-3 h-3" /> : <ArrowDownLeft className="w-3 h-3" />}
                          {pkt.direction}
                        </span>
                        <span className="px-1.5 py-0.5 rounded bg-slate-900 border border-slate-800 text-cyan-300 text-[10px] font-bold shrink-0">
                          {msgType}
                        </span>
                        <code className="text-slate-200 break-all text-[11px]">{pkt.raw}</code>
                      </div>
                    );
                  })
                )}
              </div>
            </div>

            {/* Panel 2: Nhật ký sự kiện WebSocket & Hệ thống tổng hợp */}
            <div className="bg-slate-900/90 border border-slate-800 rounded-3xl p-5 space-y-3">
              <div className="flex items-center justify-between">
                <div className="flex items-center gap-2">
                  <Terminal className="w-5 h-5 text-amber-400" />
                  <h3 className="font-bold text-sm text-slate-200">GÓI TIN WEBSOCKET & SỰ KIỆN HỆ THỐNG</h3>
                </div>
                <div className="flex items-center gap-2 font-mono">
                  <button
                    type="button"
                    onClick={async () => {
                      const lines = eventLogs.map(
                        (log) => `[${log.timestamp}] [${log.type.toUpperCase()}] ${log.message}`,
                      );
                      const ok = await copyTextToClipboard(lines.join('\n'));
                      if (ok) {
                        setCopiedWs(true);
                        setTimeout(() => setCopiedWs(false), 2000);
                      }
                    }}
                    disabled={eventLogs.length === 0}
                    className={`px-2.5 py-1 rounded-xl border text-[11px] flex items-center gap-1 cursor-pointer transition-all ${
                      copiedWs
                        ? 'bg-emerald-500/20 border-emerald-400 text-emerald-300 font-bold'
                        : 'bg-slate-800 hover:bg-slate-700 border-slate-700 text-amber-300 disabled:opacity-40 disabled:cursor-not-allowed'
                    }`}
                  >
                    {copiedWs ? (
                      <>
                        <Check className="w-3 h-3" />
                        ✓ Đã copy
                      </>
                    ) : (
                      <>
                        <Copy className="w-3 h-3" />
                        Copy nhật ký
                      </>
                    )}
                  </button>
                  <button
                    type="button"
                    onClick={() => {
                      wsService.eventLogs = [];
                      setEventLogs([]);
                    }}
                    className="px-2.5 py-1 rounded-xl bg-slate-800 hover:bg-slate-700 text-slate-300 text-[11px] flex items-center gap-1 cursor-pointer"
                  >
                    <Trash2 className="w-3 h-3" />
                    Xóa nhật ký
                  </button>
                </div>
              </div>

              <div className="bg-slate-950 rounded-2xl p-4 border border-slate-800/80 font-mono text-xs max-h-80 overflow-y-auto space-y-2">
                {eventLogs.length === 0 ? (
                  <div className="text-slate-500 py-4 text-center">Chưa có bản tin nào...</div>
                ) : (
                  eventLogs.map((log) => (
                    <div key={log.id} className="flex items-start gap-2.5 leading-relaxed">
                      <span className="text-slate-500 text-[11px] shrink-0">[{log.timestamp}]</span>
                      <span
                        className={`px-1.5 py-0.2 rounded text-[10px] font-bold shrink-0 ${
                          (log.verifyBadge === 'CAMERA+ODOM OK' || log.verifyBadge === 'CAMERA OK')
                            ? 'bg-emerald-500/25 text-emerald-300 border border-emerald-500/40'
                            : log.verifyBadge === 'ODOM ONLY'
                            ? 'bg-sky-500/25 text-sky-300 border border-sky-500/40'
                            : log.verifyBadge === 'CORRECTING'
                            ? 'bg-amber-500/25 text-amber-300 border border-amber-500/40'
                            : log.verifyBadge === 'VERIFY FAILED'
                            ? 'bg-rose-500/30 text-rose-200 border border-rose-500/50'
                            : log.type === 'move'
                            ? 'bg-amber-500/20 text-amber-300'
                            : log.type === 'ai'
                            ? 'bg-orange-500/20 text-orange-300'
                            : log.type === 'astar'
                            ? 'bg-emerald-500/20 text-emerald-300'
                            : log.type === 'espnow'
                            ? 'bg-purple-500/20 text-purple-300'
                            : log.type === 'warn'
                            ? 'bg-rose-500/20 text-rose-300'
                            : 'bg-cyan-500/20 text-cyan-300'
                        }`}
                      >
                        {log.verifyBadge ? log.verifyBadge : log.type.toUpperCase()}
                      </span>
                      <span className="text-slate-300 break-all">{log.message}</span>
                    </div>
                  ))
                )}
              </div>
            </div>
          </div>
        )}
      </main>

      <footer className="w-full max-w-7xl mx-auto pt-3 border-t border-slate-900 text-center text-xs text-slate-500 font-mono">
        Học viện Công nghệ Bưu chính Viễn thông • Đồ án tốt nghiệp Kỹ thuật Điện tử D22
      </footer>
    </div>
  );
};
