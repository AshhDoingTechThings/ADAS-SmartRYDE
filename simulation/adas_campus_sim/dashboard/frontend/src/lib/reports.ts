import type { ReportSummary } from "../types/api";

/** Stable key of a report across sources ("latest/clear_road", "dashboard/<run id>"). */
export const reportKey = (r: Pick<ReportSummary, "source" | "report_id">): string => `${r.source}/${r.report_id}`;
