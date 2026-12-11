import React, { useState } from 'react';
import { BookText, Download, FileText, Printer, Upload } from 'lucide-react';
import { RESEARCH_CASE_STUDIES } from '../../simulation/research/experimentRunner';
import { serializeReportMarkdown } from '../../simulation/research/reportGenerator';
import { useResearchStore } from '../../store/useResearchStore';

export const ResearchNotebookPanel: React.FC = () => {
  const {
    selectedCaseStudyId,
    dataset,
    notebooks,
    updateNotebook,
    exportNotebooksJSON,
    importNotebooksJSON,
  } = useResearchStore();

  const spec = RESEARCH_CASE_STUDIES.find((c) => c.id === selectedCaseStudyId) ?? RESEARCH_CASE_STUDIES[0];
  const note = notebooks[spec.id] ?? {
    experimentId: spec.id,
    updatedAtIso: '',
    researchQuestion: spec.researchQuestion,
    hypothesis: spec.hypothesis,
    observations: '',
    interpretation: '',
    limitations: '',
    conclusion: '',
    linkedDatasetId: dataset.id,
  };

  const [jsonBox, setJsonBox] = useState('');

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <div>
            <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
              <BookText className="w-4 h-4" />
              Local Research Notebook — Case Study {spec.number}
            </h3>
            <p className="text-[11px] text-slate-400">
              Linked Dataset: <span className="font-mono text-[#E8E9E2]">{dataset.id}</span> | Persisted locally in `localStorage` (offline).
            </p>
          </div>
          <div className="flex gap-2 text-xs">
            <button
              type="button"
              onClick={() => setJsonBox(exportNotebooksJSON())}
              className="px-3 py-1.5 rounded bg-emerald-600 hover:bg-emerald-500 text-white font-medium inline-flex items-center gap-1"
            >
              <Download className="w-3.5 h-3.5" /> Export Notebook JSON
            </button>
            <button
              type="button"
              onClick={() => jsonBox && importNotebooksJSON(jsonBox)}
              className="px-3 py-1.5 rounded bg-amber-600 hover:bg-amber-500 text-white font-medium inline-flex items-center gap-1"
            >
              <Upload className="w-3.5 h-3.5" /> Import JSON
            </button>
          </div>
        </div>

        <div className="grid grid-cols-1 md:grid-cols-2 gap-3 text-xs">
          <label className="space-y-1">
            <span className="text-slate-400 block font-semibold">Research Question</span>
            <textarea
              rows={2}
              value={note.researchQuestion}
              onChange={(e) => updateNotebook({ researchQuestion: e.target.value })}
              className="w-full rounded bg-slate-950 border border-slate-700 p-2 text-slate-200"
            />
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block font-semibold">Hypothesis</span>
            <textarea
              rows={2}
              value={note.hypothesis}
              onChange={(e) => updateNotebook({ hypothesis: e.target.value })}
              className="w-full rounded bg-slate-950 border border-slate-700 p-2 text-slate-200"
            />
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block font-semibold">Experimental Observations</span>
            <textarea
              rows={3}
              value={note.observations}
              onChange={(e) => updateNotebook({ observations: e.target.value })}
              placeholder="Record observed signals, peak responses, or identifiability warnings..."
              className="w-full rounded bg-slate-950 border border-slate-700 p-2 text-slate-200"
            />
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block font-semibold">Engineering Interpretation</span>
            <textarea
              rows={3}
              value={note.interpretation}
              onChange={(e) => updateNotebook({ interpretation: e.target.value })}
              placeholder="Connect measured residuals/sensitivity back to physical system behavior..."
              className="w-full rounded bg-slate-950 border border-slate-700 p-2 text-slate-200"
            />
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block font-semibold">Model Limitations</span>
            <textarea
              rows={2}
              value={note.limitations}
              onChange={(e) => updateNotebook({ limitations: e.target.value })}
              placeholder="Note synthetic assumptions, unmodeled friction, or excitation limits..."
              className="w-full rounded bg-slate-950 border border-slate-700 p-2 text-slate-200"
            />
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block font-semibold">Conclusions</span>
            <textarea
              rows={2}
              value={note.conclusion}
              onChange={(e) => updateNotebook({ conclusion: e.target.value })}
              placeholder="Summarize validated findings..."
              className="w-full rounded bg-slate-950 border border-slate-700 p-2 text-slate-200"
            />
          </label>
        </div>

        {jsonBox && (
          <textarea
            rows={4}
            value={jsonBox}
            onChange={(e) => setJsonBox(e.target.value)}
            className="w-full rounded bg-slate-950 border border-slate-800 p-2 text-[11px] font-mono text-slate-300"
          />
        )}
      </div>
    </div>
  );
};

export const TechnicalReportPanel: React.FC = () => {
  const { technicalReport, buildReport, exportCurrentData } = useResearchStore();
  const [markdownPreview, setMarkdownPreview] = useState('');

  const handlePrint = () => {
    try {
      window.print();
    } catch {
      // Headless fallback
    }
  };

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
            <FileText className="w-4 h-4" />
            15-Section Technical Engineering Report Generator
          </h3>
          <div className="flex flex-wrap gap-2 text-xs no-print">
            <button
              type="button"
              onClick={buildReport}
              className="px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-semibold"
            >
              Generate Report
            </button>
            {technicalReport && (
              <>
                <button
                  type="button"
                  onClick={handlePrint}
                  className="px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-medium inline-flex items-center gap-1"
                >
                  <Printer className="w-3.5 h-3.5" /> Print / Save as PDF
                </button>
                <button
                  type="button"
                  onClick={() => setMarkdownPreview(serializeReportMarkdown(technicalReport))}
                  className="px-3 py-1.5 rounded bg-emerald-600 hover:bg-emerald-500 text-white font-medium"
                >
                  Preview Markdown
                </button>
                <button
                  type="button"
                  onClick={() => setMarkdownPreview(exportCurrentData('csv').slice(0, 1400))}
                  className="px-3 py-1.5 rounded bg-slate-800 hover:bg-slate-700 border border-slate-600 text-slate-200 font-medium"
                >
                  Preview CSV Data
                </button>
              </>
            )}
          </div>
        </div>

        {technicalReport ? (
          <div className="rounded-lg border border-slate-800 bg-slate-950/90 p-5 space-y-4 text-xs text-slate-200">
            <div className="border-b border-slate-800 pb-3 flex flex-wrap justify-between gap-2">
              <div>
                <h4 className="text-base font-bold text-white">{technicalReport.sections.experimentTitle}</h4>
                <div className="text-slate-400">Generated: {technicalReport.generatedAtIso}</div>
              </div>
              <span className="px-2.5 py-1 rounded bg-amber-500/20 text-amber-200 font-mono self-start">
                DATA SOURCE: {technicalReport.sections.dataSource}
              </span>
            </div>

            <div className="grid grid-cols-1 md:grid-cols-2 gap-4">
              <div>
                <div className="font-semibold text-[#E8E9E2]">Research Question &amp; Objective</div>
                <p className="mt-1 text-slate-300">{technicalReport.sections.researchQuestion}</p>
                <p className="mt-1 text-slate-400">{technicalReport.sections.objective}</p>
              </div>
              <div>
                <div className="font-semibold text-[#E8E9E2]">Configuration &amp; Sampling</div>
                <p className="mt-1 text-slate-300">{technicalReport.sections.experimentalConfiguration}</p>
                <p className="mt-1 text-slate-400">{technicalReport.sections.samplingConfiguration}</p>
              </div>
            </div>

            <div>
              <div className="font-semibold text-[#E8E9E2] mb-1">Parameters &amp; Provenance</div>
              <div className="overflow-x-auto">
                <table className="w-full text-left font-mono text-[11px]">
                  <thead className="text-slate-400 border-b border-slate-800">
                    <tr>
                      <th className="py-1 px-2">Parameter</th>
                      <th className="py-1 px-2">Value</th>
                      <th className="py-1 px-2">Unit</th>
                      <th className="py-1 px-2">Provenance</th>
                    </tr>
                  </thead>
                  <tbody className="divide-y divide-slate-800/70">
                    {technicalReport.sections.parametersAndUnits.map((p, i) => (
                      <tr key={`${p.name}-${i}`}>
                        <td className="py-1 px-2">{p.name}</td>
                        <td className="py-1 px-2 text-emerald-300">{p.value}</td>
                        <td className="py-1 px-2 text-slate-400">{p.unit}</td>
                        <td className="py-1 px-2 text-amber-300">{p.kind}</td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </div>

            <div className="grid grid-cols-1 md:grid-cols-2 gap-4">
              <div>
                <div className="font-semibold text-[#E8E9E2]">Results &amp; Error Analysis</div>
                <ul className="mt-1 list-disc list-inside space-y-1 text-slate-300">
                  {technicalReport.sections.resultsSummary.map((r, i) => (
                    <li key={i}>{r}</li>
                  ))}
                  {technicalReport.sections.errorAnalysis.map((e, i) => (
                    <li key={`err-${i}`} className="text-amber-200">{e}</li>
                  ))}
                </ul>
              </div>
              <div>
                <div className="font-semibold text-[#E8E9E2]">Discussion, Limitations &amp; Conclusion</div>
                <p className="mt-1 text-slate-300">{technicalReport.sections.discussion}</p>
                <p className="mt-1 text-amber-200/90">Limitations: {technicalReport.sections.limitations}</p>
                <p className="mt-1 text-emerald-200">Conclusion: {technicalReport.sections.conclusion}</p>
              </div>
            </div>
          </div>
        ) : (
          <div className="py-8 text-center text-xs text-slate-400">
            Click `Generate Report` above to synthesize the active experiment configuration, DAQ dataset provenance, System ID / Optimization / Monte Carlo results, and Research Notebook notes.
          </div>
        )}

        {markdownPreview && (
          <pre className="rounded border border-slate-800 bg-slate-950 p-3 text-[11px] font-mono text-slate-300 max-h-52 overflow-auto">
            {markdownPreview}
          </pre>
        )}
      </div>
    </div>
  );
};
