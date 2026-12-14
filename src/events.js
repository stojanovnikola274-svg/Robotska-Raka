
class EventBus extends EventTarget {
  on(type, handler) {
    const fn = (e) => handler(e.detail)
    this.addEventListener(type, fn)
    return () => this.removeEventListener(type, fn)
  }
  emit(type, detail) {
    this.dispatchEvent(new CustomEvent(type, { detail }))
  }
}
export const bus = new EventBus()
