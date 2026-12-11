import React, { useMemo, useState } from 'react';
import {
  ArrowRight,
  Award,
  BookOpen,
  Bot,
  CircuitBoard,
  Compass,
  Cpu,
  ExternalLink,
  Eye,
  Factory,
  FlaskConical,
  GraduationCap,
  Layers,
  Network,
  Sparkles,
  UserCheck,
  Users,
} from 'lucide-react';
import { ASSESSMENT_QUESTIONS } from '../academy/assessments';
import { ALL_LESSONS, LEARNING_MODULES } from '../academy/curriculum';
import { EXPERIMENTS } from '../academy/experiments';
import type { AppViewMode } from '../academy/types';
import { ROBOT_PRESETS } from '../math/robots';
import type { InspectorTab } from '../store/useLabStore';

interface AboutUsViewProps {
  onNavigateMode: (mode: AppViewMode, workbenchTab?: InspectorTab) => void;
}

interface PortraitFrameProps {
  src: string;
  alt: string;
  name: string;
  initials: string;
  expectedPath: string;
  accent: 'primary' | 'secondary';
}

const PortraitFrame: React.FC<PortraitFrameProps> = ({
  src,
  alt,
  name,
  initials,
  expectedPath,
  accent,
}) => {
  const [imgFailed, setImgFailed] = useState(false);
  const borderClass =
    accent === 'primary'
      ? 'border-[#71899B] shadow-md shadow-[#141E2B]/70'
      : 'border-[#B2C1C5]/55 shadow-md shadow-[#141E2B]/70';
  const cornerClass = accent === 'primary' ? 'border-[#B2C1C5]' : 'border-[#71899B]';

  return (
    <div className="relative group">
      {/* Subtle architectural corner markers */}
      <span aria-hidden="true" className={`absolute -top-2 -left-2 w-5 h-5 border-t-2 border-l-2 ${cornerClass} rounded-tl-sm`} />
      <span aria-hidden="true" className={`absolute -bottom-2 -right-2 w-5 h-5 border-b-2 border-r-2 ${cornerClass} rounded-br-sm`} />

      <div className={`relative overflow-hidden rounded-xl border bg-[#26394D] ${borderClass}`}>
        {!imgFailed ? (
          <img
            src={src}
            alt={alt}
            loading="lazy"
            onError={() => setImgFailed(true)}
            className="w-full aspect-[4/5] object-cover object-top block transition-transform duration-500 group-hover:scale-[1.015] motion-reduce:transition-none motion-reduce:transform-none"
          />
        ) : (
          <div
            role="img"
            aria-label={`${alt} (awaiting supplied asset at ${expectedPath})`}
            className="w-full aspect-[4/5] flex flex-col items-center justify-center p-6 text-center bg-gradient-to-b from-[#405B72]/55 via-[#26394D] to-[#141E2B]"
          >
            <div className="w-20 h-20 rounded-full border-2 border-[#71899B] bg-[#405B72]/60 text-[#E8E9E2] flex items-center justify-center text-2xl font-bold tracking-wider mb-4">
              {initials}
            </div>
            <p className="text-sm font-semibold text-[#E8E9E2]">{name}</p>
            <p className="mt-1 text-xs text-[#B2C1C5] max-w-[240px]">
              Portrait asset not yet placed in repository. Add the supplied photograph at:
            </p>
            <code className="mt-2 px-2.5 py-1 rounded bg-[#141E2B] border border-[#71899B]/60 text-[11px] font-mono text-[#E8E9E2]">
              {expectedPath}
            </code>
          </div>
        )}
      </div>
    </div>
  );
};

export const AboutUsView: React.FC<AboutUsViewProps> = ({ onNavigateMode }) => {
  const metrics = useMemo(
    () => [
      {
        label: 'Academy Modules',
        value: LEARNING_MODULES.length,
        detail: 'Structured engineering tracks',
      },
      {
        label: 'Interactive Lessons',
        value: ALL_LESSONS.length,
        detail: 'KaTeX theory & knowledge checks',
      },
      {
        label: 'Guided Experiments',
        value: EXPERIMENTS.length,
        detail: 'Hands-on simulation labs',
      },
      {
        label: 'Assessment Items',
        value: ASSESSMENT_QUESTIONS.length,
        detail: 'MCQ, numerical & design checks',
      },
      {
        label: 'Manipulator Models',
        value: Object.keys(ROBOT_PRESETS).length,
        detail: 'Planar to PUMA 560 benchmark',
      },
      {
        label: 'Simulation Studios',
        value: 5,
        detail: 'Workbench, Factory, PLC, SCADA, Research',
      },
    ],
    []
  );

  const disciplines: Array<{
    title: string;
    description: string;
    icon: React.ComponentType<{ className?: string }>;
    mode: AppViewMode;
    workbenchTab?: InspectorTab;
    ctaLabel: string;
  }> = [
    {
      title: 'Robotics Mechanics & Kinematics',
      description:
        'Denavit–Hartenberg coordinate frames, homogeneous transforms, analytical inverse kinematics, Jacobians, and workspace analysis.',
      icon: Compass,
      mode: 'workbench',
      workbenchTab: 'inspector',
      ctaLabel: 'Open Kinematics Lab',
    },
    {
      title: 'Robot Dynamics & Motion Control',
      description:
        'Recursive Newton–Euler inverse dynamics, inertia decomposition, Cartesian planning, collision checks, and computed-torque control.',
      icon: Cpu,
      mode: 'workbench',
      workbenchTab: 'dynamics',
      ctaLabel: 'Open Dynamics & Control',
    },
    {
      title: 'Computer Vision & Visual Servoing',
      description:
        'Pinhole camera projection, HSV color segmentation, feature centroids, IBVS image-based visual servoing, and behavior trees.',
      icon: Eye,
      mode: 'workbench',
      workbenchTab: 'vision-servo',
      ctaLabel: 'Open Vision Lab',
    },
    {
      title: 'Mobile Robotics & Autonomous Navigation',
      description:
        'Differential-drive kinematics, 2D LiDAR raycasting, occupancy grid mapping, A* path planning, Pure Pursuit, and EKF localization.',
      icon: Bot,
      mode: 'workbench',
      workbenchTab: 'mobile-base',
      ctaLabel: 'Open Mobile Robotics',
    },
    {
      title: 'Multi-Robot Collaboration',
      description:
        'Coordinated dual-arm cells, shared grasp synthesis, kinematic calibration, impedance control, and sampling-based RRT/PRM planning.',
      icon: Users,
      mode: 'workbench',
      workbenchTab: 'multi-robot',
      ctaLabel: 'Open Dual-Robot Cell',
    },
    {
      title: 'Smart Factory & Digital Twins',
      description:
        'Configurable virtual production lines, conveyors, workstation scheduling, discrete-event simulation, quality inspection, and OEE analytics.',
      icon: Factory,
      mode: 'factory',
      ctaLabel: 'Open Factory Studio',
    },
    {
      title: 'PLC Programming & Industrial Automation',
      description:
        'Deterministic virtual PLC scans, executable ladder logic with timers & counters, function-block graphs, SFC, HMI, and robot sequencing.',
      icon: CircuitBoard,
      mode: 'plc',
      ctaLabel: 'Open PLC Studio',
    },
    {
      title: 'Industrial Networks & SCADA',
      description:
        'Network topologies, IPv4 subnetting, Modbus TCP/RTU with CRC-16, OPC UA models, SCADA quality states, Historian trends, and distributed PLCs.',
      icon: Network,
      mode: 'network',
      ctaLabel: 'Open Net / SCADA',
    },
  ];

  const principles = [
    {
      title: 'Learn by Experimenting',
      body: 'Engineering concepts become clearer when students can modify parameters, observe behavior and test their understanding.',
    },
    {
      title: 'Mathematics Meets Simulation',
      body: 'Connect theoretical equations with visible engineering behavior and computational models.',
    },
    {
      title: 'Explore Real Engineering Systems',
      body: 'From individual robot manipulators to distributed industrial automation, demonstrate how engineering systems work together.',
    },
    {
      title: 'Accessible Engineering Education',
      body: 'Make practical engineering experimentation accessible through a local-first, ₹0-cost educational platform.',
    },
  ];

  const professorInterests = [
    'System Dynamics & Control',
    'Bond Graph Modelling',
    'Robotics',
    'Mechatronics',
    'Mechanisms & Machines',
    'Simulation',
    'Biomechanics & Rehabilitation Prosthetics',
    'Innovative Engineering Teaching Methodologies',
  ];

  return (
    <main className="flex-1 min-h-0 overflow-y-auto bg-[#141E2B] text-[#E8E9E2]">
      {/* 1. HERO SECTION — THE VISION */}
      <section
        aria-labelledby="about-hero-heading"
        className="relative overflow-hidden border-b border-[#405B72] bg-gradient-to-b from-[#26394D]/75 via-[#141E2B] to-[#141E2B]"
      >
        {/* Lightweight technical coordinate grid background */}
        <div
          aria-hidden="true"
          className="pointer-events-none absolute inset-0 opacity-25"
          style={{
            backgroundImage:
              'linear-gradient(to right, rgba(178,193,197,0.14) 1px, transparent 1px), linear-gradient(to bottom, rgba(178,193,197,0.14) 1px, transparent 1px)',
            backgroundSize: '44px 44px',
          }}
        />
        <svg
          aria-hidden="true"
          viewBox="0 0 1200 360"
          className="pointer-events-none absolute -right-12 top-0 h-full w-auto opacity-25 motion-reduce:animate-none"
        >
          <circle cx="960" cy="180" r="140" fill="none" stroke="#71899B" strokeWidth="1" strokeDasharray="6 6" />
          <circle cx="960" cy="180" r="220" fill="none" stroke="#B2C1C5" strokeWidth="1" strokeDasharray="3 8" />
          <path d="M740 180 L1180 180 M960 10 L960 350" stroke="#405B72" strokeWidth="1" />
        </svg>

        <div className="relative mx-auto max-w-6xl px-5 sm:px-8 py-14 sm:py-20">
          <div className="inline-flex items-center gap-2 rounded-full border border-[#71899B]/60 bg-[#26394D] px-3 py-1 text-[11px] font-medium tracking-wider uppercase text-[#B2C1C5]">
            <Sparkles className="w-3.5 h-3.5 text-[#E8E9E2]" />
            <span>Independent Engineering Education Initiative</span>
          </div>

          <h1
            id="about-hero-heading"
            className="mt-5 max-w-3xl text-3xl sm:text-5xl font-bold tracking-tight text-[#E8E9E2] leading-[1.12]"
          >
            Engineering Beyond the Textbook.
          </h1>

          <p className="mt-5 max-w-2xl text-sm sm:text-base text-[#B2C1C5] leading-relaxed">
            An interactive environment for exploring robotics, mechanics, intelligent automation and industrial control — bringing mathematical foundations and practical engineering concepts together through simulation.
          </p>

          <div className="mt-8 flex flex-wrap items-center gap-3">
            <button
              type="button"
              onClick={() => onNavigateMode('workbench')}
              className="inline-flex items-center gap-2 rounded-md bg-[#71899B] hover:bg-[#B2C1C5] px-4 py-2.5 text-xs sm:text-sm font-semibold text-[#141E2B] transition-colors cursor-pointer"
            >
              <Cpu className="w-4 h-4" />
              <span>Explore Robotics Workbench</span>
              <ArrowRight className="w-4 h-4" />
            </button>

            <button
              type="button"
              onClick={() => onNavigateMode('academy')}
              className="inline-flex items-center gap-2 rounded-md border border-[#71899B] bg-[#26394D] hover:bg-[#405B72] px-4 py-2.5 text-xs sm:text-sm font-medium text-[#E8E9E2] transition-colors cursor-pointer"
            >
              <BookOpen className="w-4 h-4" />
              <span>Open Robotics Academy</span>
            </button>
          </div>
        </div>
      </section>

      {/* 2. SHORT PLATFORM INTRODUCTION */}
      <section aria-labelledby="platform-intro-heading" className="mx-auto max-w-6xl px-5 sm:px-8 py-10 border-b border-[#405B72]">
        <div className="grid grid-cols-1 lg:grid-cols-12 gap-6 items-start">
          <div className="lg:col-span-4">
            <p className="text-[11px] font-semibold uppercase tracking-widest text-[#71899B]">
              Platform Identity
            </p>
            <h2 id="platform-intro-heading" className="mt-1.5 text-xl sm:text-2xl font-semibold text-[#E8E9E2]">
              Robotics Mechanics and Control
            </h2>
          </div>
          <div className="lg:col-span-8 text-sm text-[#E8E9E2] leading-relaxed space-y-3">
            <p>
              Robotics Mechanics and Control is a browser-native, local-first engineering platform built to bridge analytical theory and live computation. Students inspect exact Denavit–Hartenberg matrices, Jacobians, dynamic torques, visual servo loops, mobile navigation, smart manufacturing cells, PLC ladder scans, and industrial SCADA telemetry in one cohesive workspace.
            </p>
            <p className="text-[#B2C1C5] text-xs sm:text-sm">
              Every mathematical engine runs deterministically offline with ₹0 licensing or cloud requirements, accompanying a structured curriculum of modules, guided experiments, and self-assessment checks.
            </p>
          </div>
        </div>
      </section>

      {/* 3. CREATOR PROFILE — RAHUL GUPTA (Asymmetric Editorial Layout) */}
      <section aria-labelledby="creator-heading" className="mx-auto max-w-6xl px-5 sm:px-8 py-12 sm:py-16 border-b border-[#405B72]">
        <div className="grid grid-cols-1 lg:grid-cols-12 gap-8 lg:gap-12 items-center">
          <div className="lg:col-span-4 max-w-sm mx-auto lg:max-w-none w-full">
            <PortraitFrame
              src="/images/rahul-gupta.jpg"
              alt="Portrait of Rahul Gupta, creator of the Robotics Mechanics and Control platform, standing in front of the NIT Jalandhar entrance"
              name="Rahul Gupta"
              initials="RG"
              expectedPath="public/images/rahul-gupta.jpg"
              accent="primary"
            />
          </div>

          <div className="lg:col-span-8 space-y-5">
            <div>
              <div className="inline-flex items-center gap-2 text-[11px] font-semibold uppercase tracking-widest text-[#B2C1C5]">
                <UserCheck className="w-3.5 h-3.5" />
                <span>Creator &amp; Developer</span>
              </div>
              <h2 id="creator-heading" className="mt-1.5 text-2xl sm:text-3xl font-bold text-[#E8E9E2]">
                Rahul Gupta
              </h2>
              <p className="mt-1 text-xs sm:text-sm text-[#B2C1C5]">
                Mechanical Engineering · Dr. B. R. Ambedkar National Institute of Technology Jalandhar
              </p>
            </div>

            <div className="space-y-3 text-sm sm:text-[15px] text-[#E8E9E2] leading-relaxed border-l-2 border-[#71899B] pl-4">
              <p>
                Rahul Gupta is the creator of the Robotics Mechanics and Control platform, an independent engineering education initiative developed to make complex robotics and automation concepts more interactive and accessible.
              </p>
              <p>
                With an academic background in Mechanical Engineering at Dr. B. R. Ambedkar National Institute of Technology Jalandhar, he brings together engineering fundamentals, programming and software development to create practical learning experiences.
              </p>
              <p>
                His vision is to connect mathematical theory with interactive experimentation — enabling students to explore robotic mechanisms, motion, control systems and industrial automation through simulation.
              </p>
            </div>

            <div className="pt-2">
              <p className="text-[11px] font-semibold uppercase tracking-wider text-[#B2C1C5] mb-2.5">
                Project Focus &amp; Engineering Interests
              </p>
              <div className="grid grid-cols-1 sm:grid-cols-3 gap-3">
                <div className="rounded-lg border border-[#71899B]/45 bg-[#26394D] p-3">
                  <p className="text-xs font-semibold text-[#E8E9E2]">Engineering &amp; Robotics</p>
                  <p className="mt-1 text-[11px] text-[#B2C1C5]">
                    Kinematic chains, dynamics, control loops, and industrial automation behavior.
                  </p>
                </div>
                <div className="rounded-lg border border-[#71899B]/45 bg-[#26394D] p-3">
                  <p className="text-xs font-semibold text-[#E8E9E2]">Software &amp; Simulation</p>
                  <p className="mt-1 text-[11px] text-[#B2C1C5]">
                    Deterministic TypeScript math engines, real-time 3D viewports, and local-first tools.
                  </p>
                </div>
                <div className="rounded-lg border border-[#71899B]/45 bg-[#26394D] p-3">
                  <p className="text-xs font-semibold text-[#E8E9E2]">Accessible Technical Education</p>
                  <p className="mt-1 text-[11px] text-[#B2C1C5]">
                    Open, zero-cost interactive experimentation alongside mathematical proofs.
                  </p>
                </div>
              </div>
            </div>
          </div>
        </div>
      </section>

      {/* 4. FACULTY PROFILE — PROFESSOR JOSEPH ANAND VAZ (Complementary Reversed Editorial Layout) */}
      <section aria-labelledby="faculty-heading" className="mx-auto max-w-6xl px-5 sm:px-8 py-12 sm:py-16 border-b border-[#405B72]">
        <div className="rounded-2xl border border-[#71899B]/55 bg-[#26394D] p-6 sm:p-8 lg:p-10">
          <div className="grid grid-cols-1 lg:grid-cols-12 gap-8 lg:gap-12 items-center">
            <div className="lg:col-span-8 space-y-5 order-2 lg:order-1">
              <div>
                <div className="inline-flex items-center gap-2 text-[11px] font-semibold uppercase tracking-widest text-[#B2C1C5]">
                  <GraduationCap className="w-3.5 h-3.5" />
                  <span>Academic Faculty Profile · Mechanical Engineering Context</span>
                </div>
                <h2 id="faculty-heading" className="mt-1.5 text-2xl sm:text-3xl font-bold text-[#E8E9E2]">
                  Professor Joseph Anand Vaz
                </h2>
                <p className="mt-1 text-xs sm:text-sm text-[#E8E9E2]">
                  Professor, Department of Mechanical Engineering · Dr. B. R. Ambedkar National Institute of Technology Jalandhar
                </p>
                <p className="mt-0.5 text-xs text-[#B2C1C5]">
                  Academic Qualifications: B.E. (Mechanical Engineering), M.Tech, Ph.D.
                </p>
              </div>

              <div className="space-y-3 text-sm sm:text-[15px] text-[#E8E9E2] leading-relaxed border-l-2 border-[#B2C1C5]/60 pl-4">
                <p>
                  Professor Joseph Anand Vaz is a faculty member in the Department of Mechanical Engineering at Dr. B. R. Ambedkar National Institute of Technology Jalandhar.
                </p>
                <p>
                  His academic interests span system dynamics and control, bond graph modelling, robotics, mechatronics, mechanisms and machines, and biomechanics. His work also explores simulation-based engineering education and rehabilitation-oriented prosthetic technologies.
                </p>
                <p>
                  His interdisciplinary interests connect the theoretical foundations of mechanical engineering with modelling, simulation and practical engineering applications.
                </p>
              </div>

              <div>
                <p className="text-[11px] font-semibold uppercase tracking-wider text-[#B2C1C5] mb-2">
                  Academic &amp; Research Interests
                </p>
                <div className="flex flex-wrap gap-2">
                  {professorInterests.map((interest) => (
                    <span
                      key={interest}
                      className="rounded-md border border-[#71899B]/60 bg-[#405B72] px-2.5 py-1 text-[11px] text-[#E8E9E2]"
                    >
                      {interest}
                    </span>
                  ))}
                </div>
              </div>

              <div className="pt-2 flex flex-wrap items-center justify-between gap-4 border-t border-[#405B72]">
                <a
                  href="https://departments.nitj.ac.in/dept/me/Faculty/6430445a38bff038a7806685"
                  target="_blank"
                  rel="noopener noreferrer"
                  className="inline-flex items-center gap-2 rounded-md border border-[#B2C1C5]/50 bg-[#71899B] hover:bg-[#B2C1C5] px-3.5 py-2 text-xs font-semibold text-[#141E2B] transition-colors"
                >
                  <span>View Official Faculty Profile</span>
                  <ExternalLink className="w-3.5 h-3.5" />
                </a>

                <p className="text-[11px] text-[#B2C1C5] max-w-md leading-relaxed">
                  Academic context note: This independent platform presents Professor Vaz&apos;s faculty profile strictly for academic context and does not imply co-founding, official supervision, sponsorship, or institutional endorsement by Professor Vaz or NIT Jalandhar.
                </p>
              </div>
            </div>

            <div className="lg:col-span-4 max-w-sm mx-auto lg:max-w-none w-full order-1 lg:order-2">
              <PortraitFrame
                src="/images/joseph-anand-vaz.jpg"
                alt="Portrait of Professor Joseph Anand Vaz, Professor in the Department of Mechanical Engineering at Dr. B. R. Ambedkar National Institute of Technology Jalandhar"
                name="Professor Joseph Anand Vaz"
                initials="JV"
                expectedPath="public/images/joseph-anand-vaz.jpg"
                accent="secondary"
              />
            </div>
          </div>
        </div>
      </section>

      {/* 5. EDUCATIONAL VISION & ENGINEERING DISCIPLINES */}
      <section aria-labelledby="vision-heading" className="mx-auto max-w-6xl px-5 sm:px-8 py-12 sm:py-16 border-b border-[#405B72]">
        <div className="max-w-3xl">
          <p className="text-[11px] font-semibold uppercase tracking-widest text-[#71899B]">
            Integrated Curriculum &amp; Simulation
          </p>
          <h2 id="vision-heading" className="mt-1.5 text-2xl sm:text-3xl font-bold text-[#E8E9E2]">
            From Mathematical Foundations to Intelligent Machines.
          </h2>
          <p className="mt-3 text-sm text-[#B2C1C5] leading-relaxed">
            Modern robotics spans far beyond single-arm geometry. This platform connects eight core mechanical, control, perception, and industrial automation disciplines into interactive laboratories.
          </p>
        </div>

        <div className="mt-8 grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-4 gap-4">
          {disciplines.map((d) => {
            const Icon = d.icon;
            return (
              <div
                key={d.title}
                className="flex flex-col justify-between rounded-xl border border-[#71899B]/45 hover:border-[#B2C1C5]/75 bg-[#26394D] p-4 transition-colors"
              >
                <div>
                  <div className="inline-flex items-center justify-center w-9 h-9 rounded-lg bg-[#405B72] border border-[#71899B]/60 text-[#E8E9E2] mb-3">
                    <Icon className="w-4 h-4" />
                  </div>
                  <h3 className="text-sm font-semibold text-[#E8E9E2]">{d.title}</h3>
                  <p className="mt-1.5 text-xs text-[#B2C1C5] leading-relaxed">{d.description}</p>
                </div>

                <button
                  type="button"
                  onClick={() => onNavigateMode(d.mode, d.workbenchTab)}
                  className="mt-4 inline-flex items-center gap-1.5 text-xs font-medium text-[#E8E9E2] hover:text-[#B2C1C5] rounded self-start cursor-pointer"
                >
                  <span>{d.ctaLabel}</span>
                  <ArrowRight className="w-3.5 h-3.5" />
                </button>
              </div>
            );
          })}
        </div>
      </section>

      {/* 6. PLATFORM HIGHLIGHTS (Live Computed Metrics) */}
      <section aria-labelledby="highlights-heading" className="mx-auto max-w-6xl px-5 sm:px-8 py-12 sm:py-16 border-b border-[#405B72]">
        <div className="flex flex-wrap items-end justify-between gap-4 mb-8">
          <div>
            <p className="text-[11px] font-semibold uppercase tracking-widest text-[#71899B]">
              Platform Scale (Live Application Data)
            </p>
            <h2 id="highlights-heading" className="mt-1 text-2xl font-bold text-[#E8E9E2]">
              Platform Highlights
            </h2>
          </div>
          <span className="inline-flex items-center gap-1.5 text-xs text-[#B2C1C5]">
            <Layers className="w-3.5 h-3.5 text-[#71899B]" />
            Derived directly from active curriculum &amp; simulator registries
          </span>
        </div>

        <div className="grid grid-cols-2 sm:grid-cols-3 lg:grid-cols-6 gap-3">
          {metrics.map((m) => (
            <div
              key={m.label}
              className="rounded-xl border border-[#71899B]/45 bg-[#26394D] p-4 flex flex-col justify-between"
            >
              <span className="text-2xl sm:text-3xl font-bold font-mono text-[#E8E9E2]">{m.value}</span>
              <div className="mt-2">
                <p className="text-xs font-semibold text-[#E8E9E2]">{m.label}</p>
                <p className="text-[11px] text-[#B2C1C5] mt-0.5">{m.detail}</p>
              </div>
            </div>
          ))}
        </div>
      </section>

      {/* 7. OUR PHILOSOPHY */}
      <section aria-labelledby="philosophy-heading" className="mx-auto max-w-6xl px-5 sm:px-8 py-12 sm:py-16 border-b border-[#405B72]">
        <div className="max-w-2xl mb-8">
          <p className="text-[11px] font-semibold uppercase tracking-widest text-[#71899B]">
            Educational Ethos
          </p>
          <h2 id="philosophy-heading" className="mt-1 text-2xl font-bold text-[#E8E9E2]">
            Our Philosophy
          </h2>
        </div>

        <div className="grid grid-cols-1 md:grid-cols-2 gap-4">
          {principles.map((p, idx) => (
            <div
              key={p.title}
              className="rounded-xl border border-[#71899B]/45 bg-[#26394D] p-5 flex gap-4 items-start"
            >
              <span className="shrink-0 w-7 h-7 rounded-md bg-[#405B72] border border-[#71899B] text-[#E8E9E2] text-xs font-mono font-bold flex items-center justify-center">
                0{idx + 1}
              </span>
              <div>
                <h3 className="text-sm font-semibold text-[#E8E9E2]">{p.title}</h3>
                <p className="mt-1.5 text-xs sm:text-sm text-[#B2C1C5] leading-relaxed">{p.body}</p>
              </div>
            </div>
          ))}
        </div>

        <p className="mt-6 text-xs text-[#B2C1C5] leading-relaxed max-w-3xl">
          Educational boundary: This simulation environment is designed to support learning and conceptual intuition; it complements—and does not replace—formal university instruction, physical laboratory equipment, or certified industrial engineering software.
        </p>
      </section>

      {/* 8. CLOSING STATEMENT & NAVIGATION */}
      <section aria-label="Closing navigation" className="mx-auto max-w-6xl px-5 sm:px-8 py-12">
        <div className="rounded-2xl border border-[#71899B]/55 bg-[#26394D] p-6 sm:p-8 flex flex-col lg:flex-row items-start lg:items-center justify-between gap-6">
          <div className="max-w-xl">
            <h2 className="text-lg sm:text-xl font-bold text-[#E8E9E2]">
              Ready to Explore the Laboratories?
            </h2>
            <p className="mt-1.5 text-xs sm:text-sm text-[#B2C1C5]">
              Jump straight into 3D manipulator simulation, smart factory digital twins, virtual PLC programming, SCADA networks, or structured Academy lessons.
            </p>
          </div>

          <div className="flex flex-wrap gap-2">
            <button
              type="button"
              onClick={() => onNavigateMode('workbench')}
              className="inline-flex items-center gap-1.5 rounded-md bg-[#71899B] hover:bg-[#B2C1C5] px-3 py-2 text-xs font-semibold text-[#141E2B] transition-colors cursor-pointer"
            >
              <Cpu className="w-3.5 h-3.5" />
              <span>Workbench</span>
            </button>
            <button
              type="button"
              onClick={() => onNavigateMode('factory')}
              className="inline-flex items-center gap-1.5 rounded-md border border-[#71899B] bg-[#405B72] hover:bg-[#71899B] hover:text-[#141E2B] px-3 py-2 text-xs font-medium text-[#E8E9E2] transition-colors cursor-pointer"
            >
              <Factory className="w-3.5 h-3.5" />
              <span>Factory Studio</span>
            </button>
            <button
              type="button"
              onClick={() => onNavigateMode('plc')}
              className="inline-flex items-center gap-1.5 rounded-md border border-[#71899B] bg-[#405B72] hover:bg-[#71899B] hover:text-[#141E2B] px-3 py-2 text-xs font-medium text-[#E8E9E2] transition-colors cursor-pointer"
            >
              <CircuitBoard className="w-3.5 h-3.5" />
              <span>PLC Studio</span>
            </button>
            <button
              type="button"
              onClick={() => onNavigateMode('network')}
              className="inline-flex items-center gap-1.5 rounded-md border border-[#71899B] bg-[#405B72] hover:bg-[#71899B] hover:text-[#141E2B] px-3 py-2 text-xs font-medium text-[#E8E9E2] transition-colors cursor-pointer"
            >
              <Network className="w-3.5 h-3.5" />
              <span>Net / SCADA</span>
            </button>
            <button
              type="button"
              onClick={() => onNavigateMode('experiments')}
              className="inline-flex items-center gap-1.5 rounded-md border border-[#71899B] bg-[#405B72] hover:bg-[#71899B] hover:text-[#141E2B] px-3 py-2 text-xs font-medium text-[#E8E9E2] transition-colors cursor-pointer"
            >
              <FlaskConical className="w-3.5 h-3.5" />
              <span>Experiments</span>
            </button>
            <button
              type="button"
              onClick={() => onNavigateMode('progress')}
              className="inline-flex items-center gap-1.5 rounded-md border border-[#71899B] bg-[#405B72] hover:bg-[#71899B] hover:text-[#141E2B] px-3 py-2 text-xs font-medium text-[#E8E9E2] transition-colors cursor-pointer"
            >
              <Award className="w-3.5 h-3.5" />
              <span>Progress</span>
            </button>
          </div>
        </div>
      </section>
    </main>
  );
};
