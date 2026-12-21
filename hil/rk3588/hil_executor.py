"""仅供 RK3588 Humble 固定拓扑的单线程进程使用。"""

from contextlib import ExitStack
from inspect import iscoroutinefunction
from time import monotonic

from rclpy.executors import SingleThreadedExecutor, TimeoutException
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.qos_event import QoSEventHandler
from rclpy.waitable import NumberOfEntities


class StaticExecutor(SingleThreadedExecutor):
    """保留 Humble 回调和任务分发，预建等待集合并复用句柄。"""

    def _wait_for_ready_callbacks(self, timeout_sec=None, **kwargs):
        # Action 结果及 Future 完成回调由原执行器创建，优先运行。
        with self._tasks_lock:
            for task in list(self._pending_tasks):
                if task.done() or task.cancelled():
                    del self._pending_tasks[task]
            count = len(self._ready_tasks)
        for _ in range(count):
            task = self._ready_tasks.popleft()
            if not (task.done() or task.cancelled()):
                data = self._pending_tasks[task]
                yield task, data.source_entity, data.source_node
        yield from self.ready()

    def ready(self):
        (node,) = self.get_nodes()
        groups = self.groups
        ws = self.ws
        ws.clear_entities()
        for add, handles, *_ in groups:
            for handle in handles:
                add(handle)
        # QoS 诊断保留原回调。通信用的 QoS 和消息到达通知不受诊断轮询影响。
        now = monotonic()
        waitables = self.waitables
        if now >= self.next_check:
            self.next_check = now + 0.10
            waitables = self.all_waitables
        for waitable in waitables:
            waitable.add_to_wait_set(ws)
        ws.wait(50_000_000)
        for entity in waitables:
            if entity.is_ready(ws) and self.can_execute(entity):
                yield (
                    self._make_handler(
                        entity, node, lambda e: e.take_data(), self._execute_waitable
                    ),
                    entity,
                    node,
                )
        for add, handles, kind, lookup, take, execute in groups:
            for key in ws.get_ready_entities(kind):
                entity = lookup.get(key)
                if entity is None or not self.can_execute(entity):
                    continue
                if kind == "timer" and not entity.handle.is_timer_ready():
                    continue
                if entity in self.sync:
                    group = entity.callback_group
                    if group.beginning_execution(entity):
                        try:
                            value = take(entity)
                            if kind == "timer":
                                if value:
                                    entity.callback()
                            elif value is not None:
                                entity.callback(value)
                        finally:
                            group.ending_execution(entity)
                else:
                    yield self._make_handler(entity, node, take, execute), entity, node
        raise TimeoutException()

    def run(self, node, stopping):
        self.add_node(node)
        try:
            with ExitStack() as stack:
                self.waitables = list(node.waitables)
                categories = [
                    ("timer", list(node.timers)),
                    ("subscription", list(node.subscriptions)),
                    ("client", list(node.clients)),
                    ("service", list(node.services)),
                ]
                self.sync = {
                    e
                    for _, entities in categories[:2]
                    for e in entities
                    if not iscoroutinefunction(e.callback)
                }
                counts = NumberOfEntities(num_gcs=2)
                for name, entities in categories:
                    setattr(counts, "num_" + name + "s", len(entities))
                for entity in self.waitables:
                    stack.enter_context(entity)
                    counts += entity.get_num_entities()
                stack.enter_context(self._context.handle)
                ws = self.ws = _rclpy.WaitSet(
                    counts.num_subscriptions,
                    counts.num_guard_conditions,
                    counts.num_timers,
                    counts.num_clients,
                    counts.num_services,
                    counts.num_events,
                    self._context.handle,
                )
                self.next_check = 0.0
                self.all_waitables = self.waitables
                self.waitables = [
                    w for w in self.all_waitables if not isinstance(w, QoSEventHandler)
                ]
                self.groups = []
                for name, entities in categories:
                    handles = [e.handle for e in entities]
                    for h in handles:
                        stack.enter_context(h)
                    self.groups.append(
                        (
                            getattr(ws, "add_" + name),
                            handles,
                            name,
                            {e.handle.pointer: e for e in entities},
                            getattr(self, "_take_" + name),
                            getattr(self, "_execute_" + name),
                        )
                    )
                guards = [self._guard.handle, self._sigint_gc.handle]
                for h in guards:
                    stack.enter_context(h)
                self.groups.append(
                    (ws.add_guard_condition, guards, "guard_condition", {}, None, None)
                )
                while self._context.ok() and not stopping():
                    self.spin_once()
        finally:
            self.remove_node(node)
            self.shutdown()


def spin_hil(node, stopping):
    """仅限启动前已建好全部实体的单节点。其他 Humble 版本沿用标准执行器。"""
    executor = StaticExecutor(context=node.context)
    if all(
        hasattr(executor, key)
        for key in (
            "_pending_tasks",
            "_ready_tasks",
            "_execute_subscription",
            "_execute_timer",
            "_execute_waitable",
        )
    ) and not list(node.guards):
        executor.run(node, stopping)
        return
    executor.shutdown()
    import rclpy

    while rclpy.ok(context=node.context) and not stopping():
        rclpy.spin_once(node, timeout_sec=0.05)
