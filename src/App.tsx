import { useEffect, useState } from 'react';
import {
  Award,
  BookOpen,
  CircuitBoard,
  ClipboardCheck,
  Cpu,
  Factory,
  FlaskConical,
  Info,
  Microscope,
  Network,
  SlidersHorizontal,
  Sparkles,
  Table2,
  X,
} from 'lucide-react';
import { useProgressStore } from './academy/progressStore';
import type { AppViewMode } from './academy/types';
import {
  AcademyView,
  AssessmentsView,
  ExperimentsView,
  ProgressView,
} from './components/AcademyViews';
import { AboutUsView } from './components/AboutUsView';
import { FactoryStudioView } from './components/factory/FactoryStudioView';
import { NetworkScadaStudioView } from './components/network/NetworkScadaStudioView';
import { PlcStudioView } from './components/plc/PlcStudioView';
import { ResearchStudioView } from './components/research/ResearchStudioView';
import { useFactoryStore } from './store/useFactoryStore';
import { useNetworkStore } from './store/useNetworkStore';
import { usePlcStore } from './store/usePlcStore';
import { useResearchStore } from './store/useResearchStore';
import { GuidedDemoOverlay } from './components/GuidedDemoOverlay';
import { MathInspectorPanel } from './components/MathInspectorPanel';
import { RobotConfigPanel } from './components/RobotConfigPanel';
import { Viewport3D } from './components/Viewport3D';
import { useLabStore } from './store/useLabStore';

export default function App() {
  const robotId = useLabStore((s) => s.robotId);
  const leftPanelOpen = useLabStore((s) => s.leftPanelOpen);
  const rightPanelOpen = useLabStore((s) => s.rightPanelOpen);
  const guideSectionOpen = useLabStore((s) => s.guideSectionOpen);
  const statusMessage = useLabStore((s) => s.statusMessage);

  const selectRobot = useLabStore((s) => s.selectRobot);
  const setRightPanelOpen = useLabStore((s) => s.setRightPanelOpen);
  const setGuideSectionOpen = useLabStore((s) => s.setGuideSectionOpen);
  const setActiveInspectorTab = useLabStore((s) => s.setActiveInspectorTab);
  const resetHome = useLabStore((s) => s.resetHome);
  const clearStatusMessage = useLabStore((s) => s.clearStatusMessage);

  const guidedDemoActive = useLabStore((s) => s.guidedDemoActive);
  const enterGuidedDemo = useLabStore((s) => s.enterGuidedDemo);
  const exitGuidedDemo = useLabStore((s) => s.exitGuidedDemo);

  const trajPlaying = useLabStore((s) => s.trajPlaying);
  const ctrlPlaying = useLabStore((s) => s.ctrlPlaying);
  const cartPlaying = useLabStore((s) => s.cartPlaying);
  const collabPlaying = useLabStore((s) => s.collabPlaying);
  const plannerPlaying = useLabStore((s) => s.plannerPlaying);
  const mobileSimPlaying = useLabStore((s) => s.mobileSimPlaying);
  const mobileNavPlaying = useLabStore((s) => s.mobileNavPlaying);
  const mobileManipPlaying = useLabStore((s) => s.mobileManipPlaying);
  const servoPlaying = useLabStore((s) => s.servoPlaying);
  const missionPlaying = useLabStore((s) => s.missionPlaying);
  const mobileModeEnabled = useLabStore((s) => s.mobileModeEnabled);

  // App-wide section mode synced safely with URL hash for browser Back/Forward support
  const validModes: AppViewMode[] = [
    'workbench',
    'factory',
    'plc',
    'network',
    'research',
    'academy',
    'experiments',
    'assessments',
    'progress',
    'about',
  ];
  const readHashMode = (): AppViewMode => {
    try {
      const h = window.location.hash.replace(/^#/, '') as AppViewMode;
      return validModes.includes(h) ? h : 'workbench';
    } catch {
      return 'workbench';
    }
  };
  const [appMode, setAppModeState] = useState<AppViewMode>(readHashMode);
  const setAppMode = (mode: AppViewMode) => {
    setAppModeState(mode);
    try {
      const nextHash = `#${mode}`;
      if (window.location.hash !== nextHash) {
        window.history.pushState(null, '', nextHash);
      }
    } catch {
      // Ignore history errors in restricted sandboxes
    }
  };
  useEffect(() => {
    const onHashOrPop = () => {
      setAppModeState(readHashMode());
    };
    window.addEventListener('popstate', onHashOrPop);
    window.addEventListener('hashchange', onHashOrPop);
    return () => {
      window.removeEventListener('popstate', onHashOrPop);
      window.removeEventListener('hashchange', onHashOrPop);
    };
  }, []);
  const [selectedExpId, setSelectedExpId] = useState<string>('exp-1');
  const setLastAccessedLesson = useProgressStore((s) => s.setLastAccessedLesson);

  // Mobile/tablet slide-over drawers (< lg) preserving full-screen 3D viewport
  const [mobileDrawer, setMobileDrawer] = useState<'none' | 'left' | 'right'>('none');

  // Time-based simulation playback clock (wall-clock dt in seconds, independent of frame rate)
  useEffect(() => {
    if (
      !trajPlaying &&
      !ctrlPlaying &&
      !cartPlaying &&
      !collabPlaying &&
      !plannerPlaying &&
      !mobileSimPlaying &&
      !mobileNavPlaying &&
      !mobileManipPlaying &&
      !servoPlaying &&
      !missionPlaying
    ) {
      return;
    }
    let rafId = 0;
    let last = performance.now();
    let accumStep = 0;
    const tick = (now: number) => {
      const dt = Math.min(0.1, (now - last) / 1000);
      last = now;
      accumStep += dt;
      const st = useLabStore.getState();
      if (st.trajPlaying) {
        st.setTrajTime(st.trajTime + dt * st.trajSpeed);
      } else if (st.ctrlPlaying) {
        st.setCtrlPlayTime(st.ctrlPlayTime + dt);
      } else if (st.cartPlaying) {
        st.setCartPlayTime(st.cartPlayTime + dt);
      } else if (st.collabPlaying) {
        st.setCollabTime(st.collabTime + dt);
      } else if (st.plannerPlaying) {
        st.setPlannerPlayTime(st.plannerPlayTime + dt);
      } else if (st.mobileSimPlaying) {
        st.tickMobileSimulation(dt);
      } else if (st.mobileNavPlaying) {
        st.tickMobileNavFollow(dt);
      } else if (st.mobileManipPlaying) {
        st.setMobileManipTime(st.mobileManipTime + dt);
      } else if (st.servoPlaying && accumStep >= 0.05) {
        accumStep = 0;
        st.stepServoIndex(st.servoPlayIdx + 1);
      } else if (st.missionPlaying && accumStep >= 0.14) {
        accumStep = 0;
        st.stepMissionAction();
      }
      const next = useLabStore.getState();
      if (
        next.trajPlaying ||
        next.ctrlPlaying ||
        next.cartPlaying ||
        next.collabPlaying ||
        next.plannerPlaying ||
        next.mobileSimPlaying ||
        next.mobileNavPlaying ||
        next.mobileManipPlaying ||
        next.servoPlaying ||
        next.missionPlaying
      ) {
        rafId = requestAnimationFrame(tick);
      }
    };
    rafId = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(rafId);
  }, [trajPlaying, ctrlPlaying, cartPlaying, collabPlaying, plannerPlaying, mobileSimPlaying, mobileNavPlaying, mobileManipPlaying, servoPlaying, missionPlaying]);

  // Keyboard teleoperation (WASD) when Mobile Robotics mode is active
  useEffect(() => {
    if (!mobileModeEnabled || guidedDemoActive || appMode !== 'workbench') return;
    const handleKey = (e: KeyboardEvent) => {
      const target = e.target as HTMLElement | null;
      if (
        target &&
        (target.tagName === 'INPUT' || target.tagName === 'TEXTAREA' || target.tagName === 'SELECT')
      ) {
        return;
      }
      const k = e.key.toLowerCase();
      if (!['w', 'a', 's', 'd', ' '].includes(k)) return;
      const st = useLabStore.getState();
      if (k === ' ') {
        e.preventDefault();
        st.setMobileCommand({ mode: 'twist', v: 0, omega: 0 });
        st.setMobileSimPlaying(false);
        return;
      }
      e.preventDefault();
      let v = 0;
      let omega = 0;
      if (k === 'w') v = 0.55;
      else if (k === 's') v = -0.45;
      else if (k === 'a') omega = 1.4;
      else if (k === 'd') omega = -1.4;
      st.setMobileCommand({ mode: 'twist', v, omega });
      st.setMobileSimPlaying(true);
      st.tickMobileSimulation(0.05);
    };
    window.addEventListener('keydown', handleKey);
    return () => window.removeEventListener('keydown', handleKey);
  }, [mobileModeEnabled, guidedDemoActive, appMode]);

  useEffect(() => {
    if (!statusMessage) return;
    const timer = window.setTimeout(() => clearStatusMessage(), 3500);
    return () => window.clearTimeout(timer);
  }, [statusMessage, clearStatusMessage]);

  const navItems: Array<{ label: string; active: boolean; onClick: () => void }> = [
    {
      label: 'Planar 2R',
      active: robotId === 'planar-2r',
      onClick: () => selectRobot('planar-2r'),
    },
    {
      label: 'RRP Spherical',
      active: robotId === 'rrp-spherical',
      onClick: () => selectRobot('rrp-spherical'),
    },
    {
      label: 'RPP Cylindrical',
      active: robotId === 'rpp-cylindrical',
      onClick: () => selectRobot('rpp-cylindrical'),
    },
    {
      label: 'SCARA',
      active: robotId === 'scara',
      onClick: () => selectRobot('scara'),
    },
    {
      label: 'PUMA 560',
      active: robotId === 'puma-560',
      onClick: () => selectRobot('puma-560'),
    },
    {
      label: 'Concept Guide',
      active: guideSectionOpen,
      onClick: () => {
        setRightPanelOpen(true);
        setActiveInspectorTab('inspector');
        setGuideSectionOpen(!guideSectionOpen);
      },
    },
  ];

  return (
    <div className="h-screen w-screen bg-[#141E2B] text-[#E8E9E2] flex flex-col overflow-hidden">
      {/* Compact Top Bar: [Brand] — [Mode Switcher + Workbench Nav] — [Reset Home] */}
      <header className="h-12 sm:h-14 shrink-0 flex items-center justify-between gap-4 px-3 sm:px-4 bg-[#141E2B] border-b border-[#405B72] no-print overflow-x-auto">
        <div className="flex items-center gap-3 sm:gap-4 shrink-0">
          <a
            href="#manipulator-studio"
            onClick={(e) => {
              e.preventDefault();
              setAppMode('workbench');
              selectRobot('planar-2r');
            }}
            className="inline-flex items-center gap-2 sm:gap-2.5 text-[#E8E9E2] hover:text-[#B2C1C5] transition-colors whitespace-nowrap shrink-0"
          >
            <img
              src="/images/robotics-manipulator-logo.png"
              alt="Robotics Mechanics & Control logo"
              className="h-9 sm:h-11 w-auto object-contain shrink-0 select-none"
            />
            <span className="font-display text-[13px] sm:text-[15px] font-semibold tracking-tight">
              Robotics Mechanics &amp; Control
            </span>
          </a>

          <div
            role="tablist"
            aria-label="Application Mode"
            className="flex items-center gap-1 p-0.5 bg-[#26394D] border border-[#405B72] rounded-md overflow-x-auto max-w-full"
          >
            {(
              [
                ['workbench', 'Workbench', Cpu],
                ['factory', 'Factory Studio', Factory],
                ['plc', 'PLC Studio', CircuitBoard],
                ['network', 'Net / SCADA', Network],
                ['research', 'Research', Microscope],
                ['academy', 'Academy', BookOpen],
                ['experiments', 'Experiments', FlaskConical],
                ['assessments', 'Assessments', ClipboardCheck],
                ['progress', 'Progress', Award],
                ['about', 'About Us', Info],
              ] as const
            ).map(([mode, label, Icon]) => {
              const active = appMode === mode;
              return (
                <button
                  key={mode}
                  type="button"
                  role="tab"
                  aria-selected={active}
                  onClick={() => setAppMode(mode)}
                  className={`flex items-center gap-1.5 px-2.5 py-1 text-[11px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                    active
                      ? 'bg-[#71899B] text-[#141E2B] font-semibold border border-[#B2C1C5]/60'
                      : 'text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72]/60 border border-transparent'
                  }`}
                >
                  <Icon className="w-3 h-3" />
                  <span>{label}</span>
                </button>
              );
            })}
          </div>
        </div>

        {appMode === 'workbench' && (
          <nav className="hidden xl:flex items-center gap-4 text-[12px] font-medium">
            {navItems.map((item) => (
              <button
                key={item.label}
                type="button"
                onClick={item.onClick}
                className={`py-1 transition-colors whitespace-nowrap shrink-0 cursor-pointer border-b-2 ${
                  item.active
                    ? 'text-[#E8E9E2] border-[#71899B]'
                    : 'text-[#B2C1C5] hover:text-[#E8E9E2] border-transparent'
                }`}
              >
                {item.label}
              </button>
            ))}
          </nav>
        )}

        <div className="flex items-center gap-2 shrink-0">
          <button
            type="button"
            aria-pressed={guidedDemoActive}
            onClick={() => {
              if (guidedDemoActive && appMode === 'workbench') {
                exitGuidedDemo();
              } else {
                if (!guidedDemoActive) enterGuidedDemo();
                setAppMode('workbench');
              }
            }}
            className={`inline-flex items-center gap-1.5 px-3 py-1.5 text-xs font-medium rounded-md border transition-colors whitespace-nowrap shrink-0 cursor-pointer ${
              guidedDemoActive
                ? 'bg-[#71899B] text-[#141E2B] font-semibold border-[#B2C1C5]'
                : 'bg-[#26394D] text-[#E8E9E2] border-[#71899B]/70 hover:bg-[#405B72]'
            }`}
          >
            <Sparkles className="w-3.5 h-3.5" />
            <span>{guidedDemoActive ? 'Exit Demo' : 'Guided Demo'}</span>
          </button>

          {appMode === 'workbench' ? (
            <button
              type="button"
              onClick={resetHome}
              className="px-3.5 py-1.5 text-xs font-semibold text-[#141E2B] bg-[#B2C1C5] hover:bg-[#E8E9E2] rounded-md transition-colors whitespace-nowrap shrink-0 cursor-pointer"
            >
              Reset Home
            </button>
          ) : (
            <button
              type="button"
              onClick={() => setAppMode('workbench')}
              className="px-3 py-1.5 text-xs font-medium text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B] hover:text-[#141E2B] border border-[#71899B]/70 rounded-md transition-colors whitespace-nowrap shrink-0 cursor-pointer"
            >
              Open 3D Workbench
            </button>
          )}
        </div>
      </header>

      {appMode === 'factory' && <FactoryStudioView />}
      {appMode === 'plc' && <PlcStudioView onOpenFactoryView={() => setAppMode('factory')} />}
      {appMode === 'network' && (
        <NetworkScadaStudioView
          onOpenFactoryView={() => setAppMode('factory')}
          onOpenPlcView={() => setAppMode('plc')}
        />
      )}
      {appMode === 'research' && <ResearchStudioView />}
      {appMode === 'academy' && (
        <AcademyView
          onSwitchMode={setAppMode}
          onSelectExperiment={(id) => setSelectedExpId(id)}
        />
      )}
      {appMode === 'experiments' && (
        <ExperimentsView
          selectedExperimentId={selectedExpId}
          onSelectExperiment={(id) => setSelectedExpId(id)}
          onOpenWorkbenchTab={(tab) => {
            setRightPanelOpen(true);
            setActiveInspectorTab(tab);
            setAppMode('workbench');
          }}
          onOpenFactoryTab={(tab) => {
            useFactoryStore.getState().setActiveSubTab(tab);
            setAppMode('factory');
          }}
          onOpenPlcTab={(tab) => {
            usePlcStore.getState().setActiveSubTab(tab);
            setAppMode('plc');
          }}
          onOpenNetworkTab={(tab) => {
            useNetworkStore.getState().setActiveSubTab(tab);
            setAppMode('network');
          }}
          onOpenResearchTab={(tab) => {
            useResearchStore.getState().setActiveSubTab(tab);
            setAppMode('research');
          }}
        />
      )}
      {appMode === 'assessments' && <AssessmentsView />}
      {appMode === 'progress' && (
        <ProgressView
          onOpenLesson={(lessonId) => {
            setLastAccessedLesson(lessonId);
            setAppMode('academy');
          }}
        />
      )}
      {appMode === 'about' && (
        <AboutUsView
          onNavigateMode={(mode, tab) => {
            if (tab) {
              setRightPanelOpen(true);
              setActiveInspectorTab(tab);
            }
            setAppMode(mode);
          }}
        />
      )}

      {/* Main Full-Screen Hero-First Three-Panel Engineering Workspace */}
      {appMode === 'workbench' && (
      <main className="flex-1 min-h-0 flex overflow-hidden relative">
        {/* Desktop Left Collapsible Panel */}
        {leftPanelOpen && (
          <div className="hidden lg:flex h-full shrink-0">
            <RobotConfigPanel />
          </div>
        )}

        {/* Central 3D Manipulator Viewport (~60-68% desktop width, 100% when collapsed) */}
        <section
          aria-label="3D Manipulator Simulation Viewport"
          className="flex-1 min-w-0 h-full relative"
        >
          <Viewport3D />
          <GuidedDemoOverlay />

          {/* Compact Mobile/Tablet Drawer Triggers (< lg only) */}
          <div className="lg:hidden absolute top-3.5 right-3.5 z-20 flex items-center gap-1.5">
            <button
              type="button"
              onClick={() => setMobileDrawer('left')}
              className="flex items-center gap-1.5 px-2.5 py-1.5 text-xs font-medium text-[#E8E9E2] bg-[#26394D] border border-[#71899B] rounded-md cursor-pointer"
            >
              <SlidersHorizontal className="w-3.5 h-3.5 text-[#B2C1C5]" />
              <span>Robot</span>
            </button>
            <button
              type="button"
              onClick={() => setMobileDrawer('right')}
              className="flex items-center gap-1.5 px-2.5 py-1.5 text-xs font-medium text-[#E8E9E2] bg-[#26394D] border border-[#71899B] rounded-md cursor-pointer"
            >
              <Table2 className="w-3.5 h-3.5 text-[#B2C1C5]" />
              <span>Math & Axes</span>
            </button>
          </div>
        </section>

        {/* Desktop Right Collapsible Panel */}
        {rightPanelOpen && (
          <div className="hidden lg:flex h-full shrink-0">
            <MathInspectorPanel />
          </div>
        )}

        {/* Mobile/Tablet Slide-Over Drawers (< lg) */}
        {mobileDrawer !== 'none' && (
          <div className="lg:hidden fixed inset-0 z-40 flex">
            <div
              className="fixed inset-0 bg-[#141E2B]/75"
              onClick={() => setMobileDrawer('none')}
            />
            <div
              className={`relative z-50 h-full w-[310px] max-w-[88vw] bg-[#26394D] flex flex-col shadow-xl border-r border-[#405B72] ${
                mobileDrawer === 'right' ? 'ml-auto border-r-0 border-l' : ''
              }`}
            >
              <div className="flex items-center justify-between px-3.5 py-2.5 border-b border-[#405B72] bg-[#141E2B]">
                <span className="text-xs font-semibold text-[#E8E9E2]">
                  {mobileDrawer === 'left' ? 'Robot Configuration' : 'Mathematical Inspector'}
                </span>
                <button
                  type="button"
                  onClick={() => setMobileDrawer('none')}
                  aria-label="Close drawer"
                  className="p-1 text-[#B2C1C5] hover:text-[#E8E9E2] rounded cursor-pointer"
                >
                  <X className="w-4 h-4" />
                </button>
              </div>
              <div className="flex-1 min-h-0 overflow-hidden">
                {mobileDrawer === 'left' ? <RobotConfigPanel /> : <MathInspectorPanel />}
              </div>
            </div>
          </div>
        )}

        {/* Transient status confirmation */}
        {statusMessage && (
          <div
            role="status"
            aria-live="polite"
            className="fixed bottom-4 right-4 z-40 max-w-sm px-3.5 py-2 text-xs text-[#E8E9E2] bg-[#26394D] border border-[#71899B] rounded-md shadow-md"
          >
            {statusMessage}
          </div>
        )}
      </main>
      )}
    </div>
  );
}
