"""Publication ownership only: no new path or new validity is generated."""
def effective_reference(reply,previous,now):
    if reply.get('reference') is not None:
        return reply['reference']
    if reply.get('state')=='WAIT_U0_PUBLICATION' and previous is not None and now<previous['validUntil']:
        return previous
    return None
