// Records a MediaStream (webcam or canvas) with MediaRecorder and downloads it as a video file.

const MIME_CANDIDATES = [
  'video/webm;codecs=vp9',
  'video/webm;codecs=vp8',
  'video/webm',
  'video/mp4',
];

export class StreamRecorder {
  private rec: MediaRecorder | null = null;
  private chunks: Blob[] = [];
  private startedAt = new Date();

  get recording(): boolean {
    return this.rec !== null;
  }

  /** Start recording `stream`. Returns false if recording is unsupported or already running. */
  start(stream: MediaStream | null): boolean {
    if (this.rec || !stream || typeof MediaRecorder === 'undefined') return false;
    const mimeType = MIME_CANDIDATES.find((m) => MediaRecorder.isTypeSupported(m));
    this.chunks = [];
    this.startedAt = new Date();
    this.rec = new MediaRecorder(stream, { mimeType, videoBitsPerSecond: 8_000_000 });
    this.rec.ondataavailable = (e) => { if (e.data.size > 0) this.chunks.push(e.data); };
    this.rec.start(1000); // flush a chunk every second so little is lost if the tab dies
    return true;
  }

  /** Stop recording and download the video as `<prefix>-<start time>.<ext>`. No-op if not recording. */
  async stopAndDownload(prefix: string): Promise<void> {
    const rec = this.rec;
    if (!rec) return;
    this.rec = null;
    await new Promise<void>((resolve) => {
      rec.onstop = () => resolve();
      rec.stop();
    });
    const type = rec.mimeType || 'video/webm';
    const blob = new Blob(this.chunks, { type });
    this.chunks = [];
    if (blob.size === 0) return;
    const stamp = this.startedAt.toISOString().replace(/[:.]/g, '-').slice(0, 19);
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `${prefix}-${stamp}.${type.includes('mp4') ? 'mp4' : 'webm'}`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 10_000);
  }
}
