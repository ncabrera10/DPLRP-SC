package instanceGenerator;


import java.util.ArrayList;

/**
 * This class holds the information of the EDF instance.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public class InstanceHandler {

	private String edf_instance_identifier;
	
	private int number_customers;
	
	private ArrayList<Integer> ids;
	
	private ArrayList<Double> longitudes;
	
	private ArrayList<Double> latitudes;
	
	private ArrayList<Double> service_times;
	
	
	public InstanceHandler(String edf_instance_identifier) {
		
		this.edf_instance_identifier = edf_instance_identifier;
		this.ids = new ArrayList<Integer>();
		this.longitudes = new ArrayList<Double>();
		this.latitudes = new ArrayList<Double>();
		this.service_times = new ArrayList<Double>();
		
	}
	
	public void readInstance() {
		
		// Empty!
		
	}

	
	
	// Getters and setters
	
	/**
	 * @return the edf_instance_identifier
	 */
	public String getEdf_instance_identifier() {
		return edf_instance_identifier;
	}

	/**
	 * @param edf_instance_identifier the edf_instance_identifier to set
	 */
	public void setEdf_instance_identifier(String edf_instance_identifier) {
		this.edf_instance_identifier = edf_instance_identifier;
	}

	/**
	 * @return the number_customers
	 */
	public int getNumber_customers() {
		return number_customers;
	}

	/**
	 * @param number_customers the number_customers to set
	 */
	public void setNumber_customers(int number_customers) {
		this.number_customers = number_customers;
	}

	/**
	 * @return the longitudes
	 */
	public ArrayList<Double> getLongitudes() {
		return longitudes;
	}

	/**
	 * @param longitudes the longitudes to set
	 */
	public void setLongitudes(ArrayList<Double> longitudes) {
		this.longitudes = longitudes;
	}

	/**
	 * @return the latitudes
	 */
	public ArrayList<Double> getLatitudes() {
		return latitudes;
	}

	/**
	 * @param latitudes the latitudes to set
	 */
	public void setLatitudes(ArrayList<Double> latitudes) {
		this.latitudes = latitudes;
	}

	/**
	 * @return the service_times
	 */
	public ArrayList<Double> getService_times() {
		return service_times;
	}

	/**
	 * @param service_times the service_times to set
	 */
	public void setService_times(ArrayList<Double> service_times) {
		this.service_times = service_times;
	}

	/**
	 * @return the ids
	 */
	public ArrayList<Integer> getIds() {
		return ids;
	}

	/**
	 * @param ids the ids to set
	 */
	public void setIds(ArrayList<Integer> ids) {
		this.ids = ids;
	}
	
	
}
