"""Observe one admitted trajectory; cancel and drain it on guard failure."""
import asyncio


async def observed_submission(submit, observe, period):
    admitted = asyncio.Event()
    task = asyncio.create_task(submit(admitted.set))
    ready = asyncio.create_task(admitted.wait())
    try:
        await asyncio.wait((task, ready), return_when=asyncio.FIRST_COMPLETED)
        while not task.done():
            await observe()
            if not task.done():
                await asyncio.sleep(period)
        return await task
    except BaseException:
        if not task.done():
            task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        raise
    finally:
        ready.cancel()
        await asyncio.gather(ready, return_exceptions=True)
