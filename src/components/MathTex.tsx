import { Fragment, useMemo } from 'react';
import katex from 'katex';

interface MathTexProps {
  math: string;
  display?: boolean;
  className?: string;
}

/**
 * Core offline KaTeX formula renderer.
 * Supports inline and display-mode LaTeX without network requests.
 */
export function MathTex({ math, display = false, className = '' }: MathTexProps) {
  const html = useMemo(() => {
    try {
      return katex.renderToString(math, {
        displayMode: display,
        throwOnError: false,
        strict: false,
      });
    } catch {
      return math;
    }
  }, [math, display]);

  return (
    <span
      className={`${display ? 'block overflow-x-auto max-w-full' : 'inline-block align-baseline'} ${className}`}
      dangerouslySetInnerHTML={{ __html: html }}
    />
  );
}

export interface NotationEntry {
  symbol: string;
  meaning: string;
  unit?: string;
}

export type EquationVariant = 'equation' | 'governing' | 'derivation' | 'matrix' | 'group';

interface EquationBlockProps {
  math: string;
  variant?: EquationVariant;
  title?: string;
  label?: string;
  compact?: boolean;
  notation?: NotationEntry[];
  explanation?: string;
  className?: string;
}

const VARIANT_CLASSES: Record<EquationVariant, string> = {
  equation: 'bg-[#0B1019] border-slate-800/90',
  governing: 'bg-[#0C1420] border-cyan-500/40 shadow-[inset_0_1px_0_rgba(34,211,238,0.08)]',
  derivation: 'bg-[#0B0F17] border-slate-700/80 border-l-2 border-l-cyan-500/70',
  matrix: 'bg-[#090D15] border-slate-800/90',
  group: 'bg-[#0B1018] border-amber-500/35',
};

/**
 * Standardized textbook-style equation container with comfortable margins,
 * horizontal scroll safety on wide matrices, and optional symbol legend.
 */
export function EquationBlock({
  math,
  variant = 'equation',
  title,
  label,
  compact = false,
  notation,
  explanation,
  className = '',
}: EquationBlockProps) {
  return (
    <div
      className={`eq-card rounded-md border ${VARIANT_CLASSES[variant]} ${
        compact ? 'eq-compact px-3 py-2.5' : 'px-4 py-3.5'
      } ${className}`}
    >
      {(title || label) && (
        <div className="flex items-center justify-between gap-2 mb-1.5">
          {title ? (
            <span className="text-[10.5px] font-semibold uppercase tracking-wider text-cyan-300/90">
              {title}
            </span>
          ) : (
            <span />
          )}
          {label && (
            <span className="text-[10px] font-mono text-slate-400">
              {label}
            </span>
          )}
        </div>
      )}

      <div className="overflow-x-auto py-1">
        <MathTex display math={math} />
      </div>

      {explanation && (
        <p className="mt-2 pt-2 border-t border-slate-800/75 text-[11px] text-slate-300 leading-relaxed">
          <MathRichText text={explanation} />
        </p>
      )}

      {notation && notation.length > 0 && (
        <div className="mt-2 pt-2 border-t border-slate-800/75 grid grid-cols-1 sm:grid-cols-2 gap-x-4 gap-y-1.5 text-[10.5px]">
          {notation.map((n, idx) => (
            <div key={idx} className="flex items-baseline gap-1.5 min-w-0">
              <span className="text-cyan-300 shrink-0">
                <MathTex math={n.symbol} />
              </span>
              <span className="text-slate-400 shrink-0">:</span>
              <span className="text-slate-300 leading-snug">
                {n.meaning}
                {n.unit ? (
                  <span className="ml-1 font-mono text-[9.5px] text-amber-300/90">
                    [{n.unit}]
                  </span>
                ) : null}
              </span>
            </div>
          ))}
        </div>
      )}
    </div>
  );
}

/**
 * Renders prose containing $$...$$ display math and $...$ inline math
 * seamlessly through KaTeX while preserving literal \$ currency signs.
 */
export function MathRichText({
  text,
  className = '',
}: {
  text: string;
  className?: string;
}) {
  const segments = useMemo(() => {
    const out: Array<{ kind: 'text' | 'inline' | 'display'; value: string }> = [];
    // Escape sentinel for literal \$
    const PLACEHOLDER = '\uE000';
    const safe = text.replace(/\\\$/g, PLACEHOLDER);
    const pattern = /\$\$([\s\S]+?)\$\$|\$([^$\n]+?)\$/g;
    let last = 0;
    let match: RegExpExecArray | null;
    while ((match = pattern.exec(safe)) !== null) {
      if (match.index > last) {
        out.push({
          kind: 'text',
          value: safe.slice(last, match.index).split(PLACEHOLDER).join('$'),
        });
      }
      if (match[1] !== undefined) {
        out.push({ kind: 'display', value: match[1].trim() });
      } else if (match[2] !== undefined) {
        out.push({ kind: 'inline', value: match[2].trim() });
      }
      last = match.index + match[0].length;
    }
    if (last < safe.length) {
      out.push({
        kind: 'text',
        value: safe.slice(last).split(PLACEHOLDER).join('$'),
      });
    }
    return out;
  }, [text]);

  return (
    <span className={className}>
      {segments.map((seg, i) => {
        if (seg.kind === 'display') {
          return <MathTex key={i} display math={seg.value} className="my-1.5" />;
        }
        if (seg.kind === 'inline') {
          return <MathTex key={i} math={seg.value} className="mx-0.5 text-cyan-200/95" />;
        }
        return <Fragment key={i}>{seg.value}</Fragment>;
      })}
    </span>
  );
}
