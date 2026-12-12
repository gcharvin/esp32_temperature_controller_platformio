from qtpy.QtCore import QObject, QRunnable, Qt, QThreadPool, Signal


class _Result(QObject):
    ready = Signal(object, object)


class Job(QRunnable):
    def __init__(self, work, callback):
        super().__init__()
        self.work = work
        self.result = _Result()
        self.result.ready.connect(callback, Qt.ConnectionType.QueuedConnection)

    def run(self):
        try:
            result = self.work()
        except Exception as error:
            self.result.ready.emit(None, error)
        else:
            self.result.ready.emit(result, None)

    @classmethod
    def start(cls, work, callback):
        job = cls(work, callback)
        QThreadPool.globalInstance().start(job)
        return job
