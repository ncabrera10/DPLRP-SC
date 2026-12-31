package distanceMatrices;

import java.io.IOException;
import java.util.ArrayList;

import core.ArrayDistanceMatrix;
import dataStructures.DataHandler;
import parameters.GlobalParameters;
import util.GeographicCalculator;

/**
 * This class implements an instance of a distance matrix.
 * 
 * Corresponds to the walking times matrix considering all the tasks that had not been fulfilled yet and the depot.
 * 
 * The current location, corresponds to the location of the worker at the current clock time.
 * 
 * @author nicolas.cabrera-malik
 */
public class DepotToAllWalkingTimesMatrix extends ArrayDistanceMatrix{

	/**
	 * Constructs the distance matrix
	 * @throws IOException 
	 */
	
	public DepotToAllWalkingTimesMatrix(DataHandler data, ArrayList<Integer> not_served, int current_location) throws IOException {
		
		super();
		
		// Number of nodes:
		
		int dimension = not_served.size();
			
		// Initializes the distance matrix:
		
		double[][] distances = new double[dimension][dimension];
		GeographicCalculator euc = new GeographicCalculator();
		
		// Fills the matrix:
		
			//Between depot to customers, customers to customers, and customers to the depot.
		
			for(int i = 0; i < dimension; i++) {
					
				for(int j = 0; j < dimension; j++) {

					double dist = euc.calc(data.nodes[not_served.get(i)].coor_x, data.nodes[not_served.get(i)].coor_y, data.nodes[not_served.get(j)].coor_x, data.nodes[not_served.get(j)].coor_y);
					
					if(dist <= GlobalParameters.MAX_WD_B2P) {
						distances[i][j] = dist * (1/GlobalParameters.WALKING_SPEED) * 60;
					}else {
						distances[i][j] = Double.POSITIVE_INFINITY;
					}	
				}
					
			}
			
			//The distances departing from the depot must be updated depending on the worker:
			//The starting point is the actual location of the worker.
			
			for(int j = 0; j < dimension; j++) {

				double dist = euc.calc(data.nodes[current_location].coor_x, data.nodes[current_location].coor_y, data.nodes[not_served.get(j)].coor_x, data.nodes[not_served.get(j)].coor_y);
				
				if(dist <= GlobalParameters.MAX_WD_B2P && current_location != 0) {
					distances[0][j] = dist * (1/GlobalParameters.WALKING_SPEED) * 60;
				}else {
					distances[0][j] = Double.POSITIVE_INFINITY;
				}	
				
				// Walking times towards the depot is adjusted as well: 
				
				dist = euc.calc(data.nodes[not_served.get(j)].coor_x, data.nodes[not_served.get(j)].coor_y, data.nodes[current_location].coor_x, data.nodes[current_location].coor_y);
				
				if(dist <= GlobalParameters.MAX_WD_B2P && current_location != 0) {
					distances[j][0] = dist * (1/GlobalParameters.WALKING_SPEED) * 60;
					}else {
					distances[j][0] = Double.POSITIVE_INFINITY;
				}	
					
			}
		
		
			
		// Sets the distance matrix:
		
		this.setDistances(distances);
	}
}
