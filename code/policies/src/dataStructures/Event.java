package dataStructures;

/**
 * This class represents an event of the simulation procedure:
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class Event {

	/**
	 * What happened to trigger this event?
	 */
	private final String description;
	
	/**
	 * At what time in the simulation should this happen?
	 */
	private final double clock_time;
	
	/**
	 * Node associated with this event (if any)
	 */
	
	private final Node node;
	
	/**
	 * This method creates a new event
	 * @param desc
	 * @param time
	 * @param n
	 */
	public Event(String desc, double time, Node n) {
		
		this.description = desc;
		this.clock_time = time;
		this.node = n;
		
	}
	
	

	@Override
	public String toString() {
		return "Event: "+this.description+" at "+this.clock_time+" involving node "+this.node;
	}



	/**
	 * @return the description
	 */
	public String getDescription() {
		return description;
	}

	/**
	 * @return the clock_time
	 */
	public double getClock_time() {
		return clock_time;
	}

	/**
	 * @return the node
	 */
	public Node getNode() {
		return node;
	}
	
	
	
}
