package dataStructures;

import java.util.ArrayList;

import pricingProblem.PricingProblem_Handler;

public class PulseWithLoopsTask implements Runnable{

	double[] PWeights;
	ArrayList<Integer> Path;
	ArrayList<String> PathM;
	int Thread;
	Node Head;
	int prevThread;
	int parkStatus;
	
	public PulseWithLoopsTask(Node head, double[] weights, ArrayList<Integer> path, ArrayList<String> pathM,int thread,int parking) {
		
		PWeights = weights.clone();
		Path = new ArrayList<Integer>();
		PathM = new ArrayList<String>();
		Thread = thread;
		Head = head;
		parkStatus = parking;
		
		for (int i = 0; i < path.size(); i++) {
			Path.add(path.get(i));
		}
		for (int i = 0; i < pathM.size(); i++) {
			PathM.add(pathM.get(i));
		}
	}
	@Override
	public void run() {
		try {

			if(Head instanceof CustomerNode) {
				for(Integer id_cut:Head.subsetRow_ids) {
					if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+Thread)) {
						PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+Thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+Thread)+1);

					}
				}
			}
			GraphManager.visitedMT[0][Thread] = 1;
			
			if(parkStatus == 2) {
				Head.pulseMT_parked(PWeights,Path,PathM, Thread,0);
			}else {
				Head.pulseMT(PWeights,Path,PathM, Thread);
			}
			
			GraphManager.visitedMT[0][Thread] = 0;
			if(Head instanceof CustomerNode) {
				for(Integer id_cut:Head.subsetRow_ids) {
					if(PricingProblem_Handler.getNumVecesSubsetRowIneqMT().containsKey(id_cut+"-"+Thread)) {
						PricingProblem_Handler.getNumVecesSubsetRowIneqMT().put(id_cut+"-"+Thread,PricingProblem_Handler.getNumVecesSubsetRowIneqMT().get(id_cut+"-"+Thread)-1);

					}
				}
			}
			
		} catch (InterruptedException e) {
			// TODO Auto-generated catch block
			e.printStackTrace();
		}
	}
}
