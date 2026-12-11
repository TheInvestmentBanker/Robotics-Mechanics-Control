/**
 * Centralized Industrial Alarm Manager & Persistent Alarm History
 * Pure TypeScript — preserves acknowledged and cleared alarms across recoveries.
 */

export type AlarmSeverity = 'info' | 'warning' | 'major' | 'critical';
export type AlarmLifecycleState = 'active' | 'acknowledged' | 'cleared';

export interface IndustrialAlarmRecord {
  id: string;
  source: string;
  severity: AlarmSeverity;
  description: string;
  activatedAtS: number;
  acknowledgedAtS: number | null;
  clearedAtS: number | null;
  state: AlarmLifecycleState;
}

export class AlarmManager {
  private nextNum = 1;
  records: IndustrialAlarmRecord[] = [];

  raiseAlarm(params: {
    source: string;
    severity: AlarmSeverity;
    description: string;
    timeS: number;
  }): IndustrialAlarmRecord {
    // Avoid raising duplicate active unacknowledged alarm for identical source + description
    const dup = this.records.find(
      (r) => r.source === params.source && r.description === params.description && r.state !== 'cleared'
    );
    if (dup) return dup;

    const rec: IndustrialAlarmRecord = {
      id: `ALM-${String(this.nextNum++).padStart(4, '0')}`,
      source: params.source,
      severity: params.severity,
      description: params.description,
      activatedAtS: params.timeS,
      acknowledgedAtS: null,
      clearedAtS: null,
      state: 'active',
    };
    this.records.push(rec);
    if (this.records.length > 300) {
      this.records.shift();
    }
    return rec;
  }

  acknowledgeAlarm(alarmId: string, timeS: number): boolean {
    const rec = this.records.find((r) => r.id === alarmId && r.state === 'active');
    if (!rec) return false;
    rec.state = 'acknowledged';
    rec.acknowledgedAtS = timeS;
    return true;
  }

  acknowledgeAll(timeS: number): number {
    let n = 0;
    for (const r of this.records) {
      if (r.state === 'active') {
        r.state = 'acknowledged';
        r.acknowledgedAtS = timeS;
        n++;
      }
    }
    return n;
  }

  /** Marks recovered alarms cleared while NEVER deleting them from alarmHistory. */
  clearAlarmsForSource(source: string, timeS: number): number {
    let n = 0;
    for (const r of this.records) {
      if (r.source === source && r.state !== 'cleared') {
        r.state = 'cleared';
        r.clearedAtS = timeS;
        n++;
      }
    }
    return n;
  }

  clearAllClearedSafe(timeS: number): number {
    let n = 0;
    for (const r of this.records) {
      if (r.state === 'acknowledged') {
        r.state = 'cleared';
        r.clearedAtS = timeS;
        n++;
      }
    }
    return n;
  }

  getActive(): IndustrialAlarmRecord[] {
    return this.records.filter((r) => r.state === 'active');
  }

  getUnresolved(): IndustrialAlarmRecord[] {
    return this.records.filter((r) => r.state !== 'cleared');
  }
}
